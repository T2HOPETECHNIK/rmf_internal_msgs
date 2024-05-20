import datetime
from icecream import ic
from threading import Lock
from rclpy.qos import qos_profile_system_default
from rclpy.qos import QoSDurabilityPolicy as Durability
from rclpy.qos import QoSHistoryPolicy as History
from rclpy.qos import QoSProfile
from rclpy.qos import QoSReliabilityPolicy as Reliability
from rmf_fleet_msgs.msg import FleetAlert, FleetAlertResponse

from cgh_fleet_adapter_mir_actions.mir_action import MirAction, MirActionFactory
from cgh_mc_fleet_adapter_mir.mir_api import MirAPI, MirStatus, MiRStateCode


class ActionFactory(MirActionFactory):
    def make_action(self,
                    node,
                    name,
                    mir_api,
                    update_handle,
                    fleet_config,
                    action_config) -> MirAction:
        return MilkrunDelivery(node, name, mir_api, update_handle, fleet_config, action_config)


class MilkrunDelivery(MirAction):
    def __init__(
            self,
            node,
            name,
            mir_api,
            update_handle,
            fleet_config,
            action_config
        ):
        MirAction.__init__(self, node, name, mir_api, update_handle,
                           fleet_config, action_config)

        self.execution = None
        self.mutex = Lock()
        self.start_time = None
        self.wait_timeout = action_config.get('timeout', 1800) # seconds
        self.alert_id = None
        self.move_off = False

        # Create fleet alert related publisher and subscribers
        transient_qos = QoSProfile(
            history=History.KEEP_LAST,
            depth=1,
            reliability=Reliability.RELIABLE,
            durability=Durability.TRANSIENT_LOCAL,
        )
        self.alert_response_sub = self.node.create_subscription(
            FleetAlertResponse,
            'fleet_alert_response',
            self.fleet_alert_cb,
            qos_profile=transient_qos
        )
        self.alert_pub = self.node.create_publisher(
            FleetAlert,
            'fleet_alert',
            qos_profile=transient_qos
        )


    def perform_action(self, category, description, execution):
        self.start_time = self.node.get_clock().now().nanoseconds / 1e9
        if description.get('timeout') is not None:
            self.wait_timeout = description['timeout']
        # Check that the perform action category matches
        match category:
            case 'wait_until':
                self.node.get_logger().info(
                    f'Robot [{self.name}] will start to perform wait_until '
                    f'action with a timeout of {self.wait_timeout} seconds.'
                )
                # We'll need to publish an alert to begin the waiting
                msg = FleetAlert()
                msg.id = datetime.datetime.now().strftime(
                    # "fleet-alert-%Y-%m-%d-%H-%M-%S")
                    "test")
                msg.title = f'Robot {self.name} has begun waiting'
                msg.display = False
                msg.tier = FleetAlert.TIER_INFO
                msg.responses_available = ['timeout', 'move_off']
                msg.task_id = self.update_handle.more().current_task_id()
                self.alert_pub.publish(msg)
                self.node.get_logger().info(
                    f'[{self.name}] Published fleet alert [{msg.id}]'
                )
                # Store this execution object
                self.alert_id = msg.id
                self.execution = execution
                

            case _:
                self.node.get_logger().info(
                    f'Invalid perform action [{category}] passed to '
                    f'MilkrunDelivery, ending action.')
                execution.finished()

    def update_action(self):
        with self.mutex:
            if self.execution is None:
                return
            # Check if action has been cancelled or killed
            if not self.execution.okay():
                self.node.get_logger().info(
                    f'[{self.name}] wait_until action has been killed/canceled.'
                )
                return True

            # Check if we've received a move-off signal
            if self.move_off:
                self.node.get_logger().info(
                    f'[{self.name}] received move-off signal, marking action as '
                    f'completed.'
                )
                self.execution.finished()
                return True

            # Check if the timeout has passed
            now = self.node.get_clock().now().nanoseconds / 1e9
            if now > self.start_time + self.wait_timeout:
                self.node.get_logger().info(
                    f'Robot [{self.name}] has completed waiting for '
                    f'{self.wait_timeout} seconds without move-off signal, '
                    f'ending action and marking delivery as incomplete.'
                )
                return True

            # Log the robot waiting every 5 minutes
            if (now - self.start_time)%60 == 0:
                min_passed = round((now - self.start_time)/60)
                self.node.get_logger().info(
                    f'{min_passed} minutes have passed since robot [{self.name}] '
                    f'started its waiting action.'
                )

            return False

    def fleet_alert_cb(self, msg):
        if not self.alert_id:
            return
        if msg.id != self.alert_id:
            return

        if msg.response == 'move_off' or msg.response == 'timeout':
            # We've received a signal to move off due to completed delivery or a
            # timeout. Either way, we mark it accordingly.
            with self.mutex:
                # if msg.response == 'timeout':
                #     self.incomplete_delivery = True
                self.move_off = True
