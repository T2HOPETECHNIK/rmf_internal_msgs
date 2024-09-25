import sys
import yaml
import argparse
import ssl
import threading
from flask import Flask, request, jsonify

import rclpy
from rclpy.node import Node
from rmf_fleet_msgs.msg import RTLSState
from rclpy.qos import QoSProfile, DurabilityPolicy
from datetime import datetime
import nudged

app = Flask(__name__)

RTLS_ADAPTER = None
CONFIG = None


class RTLSAdapter(Node):

    def __init__(self, CONFIG):
        super().__init__("rtls_adapter")
        self.rmf_coordinates = CONFIG.get("rmf_coordinates", [])
        self.cadi_coordinates = CONFIG.get("cadi_coordinates", [])
        if self.rmf_coordinates == [] or self.cadi_coordinates == []:
            print("Please provide coordinates for in rmf and cadi map for transformation, exiting")
            exit(1)
        if len(self.rmf_coordinates) != len(self.cadi_coordinates):
            print("Size of coordinates doesn't tally, unable to perform transformation calculation, exiting")
            exit(1)
        self.setup_transformations(self.rmf_coordinates, self.cadi_coordinates)
        self.last_message = None
        self.last_message_time = None
        qos_profile = QoSProfile(durability=DurabilityPolicy.TRANSIENT_LOCAL, depth=5)
        self.rtls_interace_pub = self.create_publisher(RTLSState, "rtls_state", qos_profile)

    def setup_transformations(self, rmf_coordinates, cadi_coordinates):
        self.transforms = {
            "rmf_to_cadi": nudged.estimate(rmf_coordinates, cadi_coordinates),
            "cadi_to_rmf": nudged.estimate(cadi_coordinates, rmf_coordinates),
        }
        self.transforms["orientation_offset"] = self.transforms["rmf_to_cadi"].get_rotation()
        mse = nudged.estimate_error(self.transforms["rmf_to_cadi"], rmf_coordinates, cadi_coordinates)
        print(f"Coordinate transformation error: {mse}")
        print("RMF to Cadi transform:")
        print(f"rotation:{self.transforms['rmf_to_cadi'].get_rotation()}")
        print(f"scale:{self.transforms['rmf_to_cadi'].get_scale()}")
        print(f"trans:{self.transforms['rmf_to_cadi'].get_translation()}")
        print("Cadi to RMF transform:")
        print(f"rotation:{self.transforms['cadi_to_rmf'].get_rotation()}")
        print(f"scale:{self.transforms['cadi_to_rmf'].get_scale()}")
        print(f"trans:{self.transforms['cadi_to_rmf'].get_translation()}")

    def publish_message(self, data):
        try:
            msg = RTLSState()
            msg.message_number = data["MessageID"]
            msg.event_type = data["EventType"]
            msg.entity_id = data["EntityID"]
            msg.entity_name = data["EntityName"]
            msg.date = data["Date"]
            msg.last_loc_id = data["LastLocID"]
            msg.last_loc_name = data["LastLocName"]
            msg.previous_loc_id = data["PreviousLocID"]
            msg.entity_case = data["EntityCase"]
            msg.entity_type = data["EntityType"]
            msg.entity_sub_type = data["EntitySubType"]
            msg.entity_tag_id = data["EntityTagID"]
            msg.ext_system_id = data["ExtSystemID"]
            msg.map_id = data["MapID"]
            msg.x = data["X"] * 1.0
            msg.y = data["Y"] * 1.0
            msg.z = data["Z"] * 1.0
            [transformed_x, transformed_y] = self.transforms["cadi_to_rmf"].transform([msg.x, msg.y])
            msg.transformed_x = transformed_x
            msg.transformed_y = (
                transformed_y * -1.0
            )  # because pixel coordinate z axis is pointing into plane, and robot coordinate z axis is pointing out of plane
            self.rtls_interace_pub.publish(msg)
            self.last_message = msg
            self.last_message_time = datetime.now().strftime("%Y-%m-%d %H:%M:%S")
            print(f"[{self.last_message_time}] Publishing: {self.last_message}")
            return True, ""
        except Exception as e:
            print(e)
            return False, str(e)


def define_routes():
    @app.route(CONFIG["rtls_request_endpoint"], methods=["POST", "GET"])
    def handle_rtls_message():
        if request.method == "GET":
            if RTLS_ADAPTER.last_message:
                print(f"last message received: {str(RTLS_ADAPTER.last_message)}")
                return jsonify(
                    {"message": str(RTLS_ADAPTER.last_message), "time_received": RTLS_ADAPTER.last_message_time}
                )
            else:
                return "No message received previously, please send a message using POST"
        data = request.json
        success, error_msg = RTLS_ADAPTER.publish_message(data)
        if success:
            return jsonify({"status": "Message published"}), 200
        else:
            return jsonify({"Error": error_msg}), 400


def flask_thread():
    print(f"Starting flask server at port {CONFIG['port']}")
    app.run(host="0.0.0.0", port=CONFIG["port"])


def main(argv=sys.argv):
    global RTLS_ADAPTER, CONFIG
    rclpy.init(args=argv)

    args_without_ros = rclpy.utilities.remove_ros_args(argv)
    parser = argparse.ArgumentParser(
        prog="rtls_adapter",
        description="Configure and spin up rtls endpoints and publish as ros2 topic for rtls device ",
    )
    parser.add_argument(
        "-c", "--config_file", type=str, required=True, help="Path to the config.yaml file for this rtls adapter"
    )
    args = parser.parse_args(args_without_ros[1:])
    config_path = args.config_file

    # Load config and nav graph yamls
    with open(config_path, "r") as f:
        CONFIG = yaml.safe_load(f)["rtls_adapter"]

    RTLS_ADAPTER = RTLSAdapter(CONFIG)

    define_routes()
    flask_thread_ = threading.Thread(target=flask_thread)
    flask_thread_.start()

    rclpy.spin(RTLS_ADAPTER)

    RTLS_ADAPTER.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main(sys.argv)
