import datetime
from icecream import ic
from threading import Lock
import requests
from urllib.error import HTTPError
from rclpy.qos import qos_profile_system_default
from rclpy.qos import QoSDurabilityPolicy as Durability
from rclpy.qos import QoSHistoryPolicy as History
from rclpy.qos import QoSProfile
from rclpy.qos import QoSReliabilityPolicy as Reliability
from rmf_task_msgs.msg import Alert
from rmf_task_msgs.msg import AlertResponse
from rmf_task_msgs.msg import AlertParameter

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
        return MilkrunDelivery(
            node, name, mir_api, update_handle, fleet_config, action_config)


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
        self.kick_register = action_config.get('kick_register', None)
        self.alert = None
        self.move_off = False
        self.last_location = False
        self.end_collection = False
        self.checked_for_incomplete = False
        self.complete_deliveries = True
        self.log_timer = None
        self.fire_alarm_triggered = False
        self.category = ""
        self.save_last_location_task = ""

        # Create alert related publisher and subscribers
        transient_qos = QoSProfile(
            history=History.KEEP_LAST,
            depth=1,
            reliability=Reliability.RELIABLE,
            durability=Durability.TRANSIENT_LOCAL,
        )
        self.alert_response_sub = self.node.create_subscription(
            AlertResponse,
            'alert_response',
            self.alert_response_cb,
            qos_profile=transient_qos
        )
        self.alert_pub = self.node.create_publisher(
            Alert,
            'alert',
            qos_profile=transient_qos
        )

        # Configure mission data if complete action was signalled by completion
        # of a MIR mission
        self.mission_queue_id = None
        self.mission_name = None
        mission_name = action_config.get('mission_name', None)
        if mission_name:
            if not mission_name in self.api.known_missions:
                self.node.get_logger().info(
                    f'Mission {mission_name} not found on robot '
                    f'{self.name}! Ignoring mission configured.'
                )
                return
            mission_actions = self.api.missions_mission_id_actions_get(
                self.api.known_missions[mission_name]['guid']
            )
            if not mission_actions:
                self.node.get_logger().info(
                    f'Mission {mission_name} actions not found on robot '
                    f'{self.name}! Ignoring mission configured.'
                )
            self.mission_name = mission_name


    def perform_action(self, category, description, execution):
        self.start_time = self.node.get_clock().now().nanoseconds / 1e9
        # Retrieve task description
        location = description['location']
        last_location = description.get('last_location', False)
        end_collection = description.get('end_collection', False)
        if description.get('timeout') is not None:
            self.wait_timeout = description['timeout']
        self.category = category
        self.node.get_logger().info(f'Perform action {self.category}')
        # Check that the perform action category matches
        match category:
            case 'wait_until':
                task_id = self.update_handle.more().current_task_id()
                if not "emergency" in task_id.lower():  
                    self.save_last_location_task = task_id
                    # self.node.get_logger().info(
                    #     f'[TASK TASK no EMERGENCY] Robot [{self.name}] task id is {task_id}, saving task id for later use when checking for emergency deliveries.'
                    # )
                    
                self.node.get_logger().info(
                    f'Robot [{self.name}] will start to perform wait_until '
                    f'action with a timeout of {self.wait_timeout} seconds.'
                )
                # We'll need to publish an alert to begin the waiting
                msg = Alert()
                msg.id = datetime.datetime.now().strftime(f"alert-{self.name}-%Y-%m-%d-%H-%M-%S-%f")[:-3]

                #msg.id = datetime.datetime.now().strftime("alert-%Y-%m-%d-%H-%M-%S-%f")[:-3]
                msg.title = f'Robot [{self.name}] has begun waiting at ' + \
                            f'{location}.'
                msg.display = False
                msg.tier = Alert.TIER_INFO
                msg.responses_available = ['success', 'fail']
                msg.alert_parameters = []
                location_alert_param = AlertParameter()
                location_alert_param.name = 'type'
                location_alert_param.value = 'location_result'
                msg.alert_parameters.append(location_alert_param)
                location_name_param = AlertParameter()
                location_name_param.name = 'location_name'
                location_name_param.value = location
                msg.alert_parameters.append(location_name_param)
                msg.task_id = task_id
                self.alert_pub.publish(msg)
                self.node.get_logger().info(
                    f'Robot [{self.name}] published alert [{msg.id}] to report '
                    f'its current location.'
                )

                if (self.mission_name):
                    self.node.get_logger().info(
                        f'Queueing mission {self.mission_name} for robot '
                        f'[{self.name}]...'
                    )
                    self.mission_queue_id = self.api.queue_mission_by_name(
                        self.mission_name)
                    if not self.mission_queue_id:
                        self.node.get_logger().info(
                            f'Unable to queue mission {self.mission_name} for '
                            f'robot [{self.name}]! Marking action as completed.'
                        )
                        execution.finished()
                        return
                    self.node.get_logger().info(
                        f'Mission {self.mission_name} queued for [{self.name}] '
                        f'with mission queue id {self.mission_queue_id}'
                    )

                # Publish an additional alert if this is an end collection point
                # to let users know to collect all their items
                if end_collection:
                    msg = Alert()
                    msg.id = datetime.datetime.now().strftime(f"alert-{self.name}-%Y-%m-%d-%H-%M-%S-%f")[:-3]

                    #msg.id = datetime.datetime.now().strftime("alert-%Y-%m-%d-%H-%M-%S-%f")[:-3]
                    msg.title = f'Pickup alert'
                    msg.subtitle = \
                        f'Robot [{self.name}] has reached {location}.'
                    msg.message = \
                        f'Robot [{self.name}] has reached the end ' + \
                        f'collection point [{location}], please remove all ' + \
                        f'remaining items in the cart.'
                    msg.display = False
                    msg.tier = Alert.TIER_INFO

                    # let the end_collection point wait for a response to check if items are collected
                    msg.responses_available = ['success', 'fail']
                    msg.alert_parameters = []
                    location_alert_param = AlertParameter()
                    location_alert_param.name = 'type'
                    location_alert_param.value = 'location_result'
                    msg.alert_parameters.append(location_alert_param)
                    location_name_param = AlertParameter()
                    location_name_param.name = 'location_name'
                    location_name_param.value = location
                    msg.alert_parameters.append(location_name_param)

                    msg.task_id = self.update_handle.more().current_task_id()
                    self.alert_pub.publish(msg)
                    self.node.get_logger().info(
                        f'Robot [{self.name}] published alert [{msg.id}] to '
                        f'request users to remove remaining items in SmartCart.'
                    )

                with self.mutex:
                    # Store this execution object
                    self.alert = msg
                    self.execution = execution
                    self.last_location = last_location

            case _:
                self.node.get_logger().info(
                    f'[{self.name}] Invalid perform action [{category}] passed '
                    f'to MilkrunDelivery, ending action.')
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

            # Update register to check if kick sensor has been activated
            if (self.kick_register is not None and
                    self.register_get(self.kick_register)):
                self.node.get_logger().info(
                    f'[{self.name}] PLC register {self.kick_register} detected '
                    f'value {self.register_get(20)}, robot is ready to move off.'
                )
                self.move_off = True
            # If we are waiting for a mission to be completed, check if it has
            # completed before letting the robot move on
            mission_queue_id = self.mission_queue_id
            if (mission_queue_id):
                mission_status = self.api.mission_queue_id_get(mission_queue_id)
                if (mission_status is not None and
                        mission_status['state'] == 'Done'):
                    # Mission has completed, we can set move_off to True
                    self.node.get_logger().info(
                        f'Robot [{self.name}] has completed its mission '
                        f'{self.mission_name} with mission queue id '
                        f'{mission_queue_id}'
                    )
                    self.move_off = True
                    self.mission_queue_id = None
                if (mission_status is not None and
                        mission_status['state'] == 'Aborted'):
                    # Mission aborted for some reason, let's submit the mission
                    # again
                    new_mission_queue_id = self.api.queue_mission_by_name(
                        self.mission_name)
                    if not new_mission_queue_id:
                        # If we didn't successfully post a new mission, we'll
                        # try again in the next loop
                        return
                    self.mission_queue_id = new_mission_queue_id
                    self.node.get_logger().info(
                        f'Robot [{self.name}] aborted mission '
                        f'{self.mission_name} with queue id {mission_queue_id},'
                        f' re-submitting mission with new queue id '
                        f'{self.mission_queue_id}'
                    )
                    return

            # Check if we've received a move-off signal
            if self.move_off:
                self.node.get_logger().info(
                    f'[{self.name}] received move-off signal, marking action as'
                    f' completed.'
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
            # finish the current action in case of fire alarm and publish current alert as unsuccessful
            task_id = self.update_handle.more().current_task_id()
            len_task_id = len(task_id)
            if len_task_id > 5:
                if self.category == "wait_until":
                    if not self.alert.task_id:
                        self.node.get_logger().info(
                            f'[{self.name}] re-publishing existing Alert: '
                            f'{self.alert}'
                        )
                        self.alert.task_id = self.update_handle.more().current_task_id()
                        self.alert_pub.publish(self.alert)
                    seconds_passed = round(now - self.start_time)
                    if seconds_passed % 30 == 0:
                        self.node.get_logger().info(
                            f'{seconds_passed} seconds have passed since robot '
                            f'[{self.name}] started its waiting action.'
                            f'task_id: {task_id}'
                        )
                        # We keep publishing the alert every 30 seconds if the robot has
                        # not completed the action
                        if self.alert is not None:
                            self.node.get_logger().info(
                                f'[{self.name}] re-publishing existing Alert: '
                                f'{self.alert}'
                            )
                            self.alert_pub.publish(self.alert)
                else:
                    self.node.get_logger().info(f"Not publishing alerts action is not wait_until {self.category}")
            else:
                self.node.get_logger().info("Not publushing alerts either task_id empty or ation is not wait_until")
            return False

    def alert_response_cb(self, msg):
        if not self.alert:
            return
        if msg.id != self.alert.id:
            return

        if msg.response != 'success' and msg.response != 'fail':
            self.node.get_logger().info(
                f'Robot [{self.name}] received invalid response inside alert '
                f'response: [{msg.response}], ignoring...'
            )
            return

        # If this is a response to whether we should quiet cancel, process
        # this first
        if self.checked_for_incomplete:
            self.node.get_logger().info(
                f'Robot [{self.name}] received failed delivery flag {msg.response}, checking '
                f'for incomplete deliveries...'
            )

            if msg.response == 'success':
                # The delivery is complete, we should quiet_cancel the task
                self.node.get_logger().info(
                    f'Robot [{self.name}] received task complete signal, '
                    f'quiet cancelling task...'
                )
                task_id = self.update_handle.more().current_task_id()
                def _on_cancel(result: bool):
                    if result:
                        self.node.get_logger().info(
                            f'[{self.name}] found task [{task_id}], '
                            f'cancelling...')
                    else:
                        self.node.get_logger().info(
                            f'[{self.name}] failed to cancel task [{task_id}]')
                self.update_handle.more().unstable_quiet_cancel_task(
                    task_id,
                    ['Quiet cancelling as the deliveries are complete'],
                    lambda result: _on_cancel(result)
                )
            elif msg.response == 'fail':
                # Do nothing if there are missed deliveries
                self.node.get_logger().info(
                    f'Deliveries were incomplete, robot [{self.name}] will be '
                    f'proceeding to the end collection location'
                )
            with self.mutex:
                self.move_off = True
            return

        # General alert response to decide if robot should move off
        if msg.response == 'success':
            # We've received a signal to move off due to completed delivery
            # or a timeout. Either way, we mark it accordingly.
            self.node.get_logger().info(
                f'Robot [{self.name}] received move-off signal, delivery is '
                f'complete, marking action as completed.'
            )

        elif msg.response == 'fail':
            with self.mutex:
                self.complete_deliveries = False
            # We've received a signal to move off due to completed delivery
            # or a timeout. Either way, we mark it accordingly.
            self.node.get_logger().info(
                f'Robot [{self.name}] received timeout signal, delivery is '
                f'incomplete, marking action as completed.'
            )

        with self.mutex:
            if self.last_location:
                # We publish a new Alert to check whether all deliveries
                # for this task have been completed
                msg = Alert()
                msg.id = datetime.datetime.now().strftime(f"alert-{self.name}-%Y-%m-%d-%H-%M-%S-%f")[:-3]

                #msg.id = datetime.datetime.now().strftime("alert-%Y-%m-%d-%H-%M-%S-%f")[:-3]
                msg.title = "Robot is at final location, checking if all items have been delivered"
                msg.display = False
                msg.tier = Alert.TIER_INFO
                msg.responses_available = ['success', 'fail']
                msg.alert_parameters = []
                check_complete_param = AlertParameter()
                check_complete_param.name = 'type'
                check_complete_param.value = 'check_all_task_location_alerts'
                msg.alert_parameters.append(check_complete_param)
                msg.task_id = self.save_last_location_task
                self.alert_pub.publish(msg)
                self.node.get_logger().info(
                    f'Robot [{self.name}] published alert [{msg.id}] to check '
                    f'for incomplete deliveries.'
                )
                # Store the alert id
                self.alert = msg

                # After we're done publishing, raise the check for
                # incomplete flag
                self.checked_for_incomplete = True
            else:
                self.move_off = True

    # ------------------------------------------------------------------------------------------------------------------
    # MIR API FOR WAIT RELATED MISSIONS
    # ------------------------------------------------------------------------------------------------------------------

    def register_get(self, register: int):
        if not self.api.connected:
            return None
        try:
            response = requests.get(self.api.prefix + f'registers/{register}',
                                    headers=self.api.headers,
                                    timeout=self.api.timeout)
            if self.api.debug:
                print(f"Response: {response.headers}")
            # Response value is string, return integer of value
            return int(response.json().get('value', 0))
        except HTTPError as http_err:
            print(f"HTTP error: {http_err}")
            return None
        except Exception as err:
            print(f"Other  error: {err}")
            return None