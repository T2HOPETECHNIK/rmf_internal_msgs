import sys
import yaml
import argparse
import ssl
import threading
from flask import Flask, request, jsonify

import rclpy
from rclpy.node import Node
from rtls_interface_msgs.msg import RTLSInterface

app = Flask(__name__)

RTLS_ADAPTER = None
USERNAME = None
PASSWORD = None
CONFIG = None


class RTLSAdapter(Node):

    def __init__(self, config_yaml):
        global USERNAME, PASSWORD
        super().__init__("rtls_adapter")
        USERNAME = config_yaml["auth_username"]
        PASSWORD = config_yaml["auth_password"]
        self.rtls_interace_pub = self.create_publisher(RTLSInterface, "rtls_interface", 10)

    def publish_message(self, data):
        try:
            msg = RTLSInterface()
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
            msg.x = float(data["X"])
            msg.y = float(data["Y"])
            msg.z = float(data["Z"])

            self.rtls_interace_pub.publish(msg)
            self.get_logger().info(f"Publishing: {msg.message_number}")
            return True
        except:
            self.get_logger().error("Malformed request")
            return False


def check_auth(username, password):
    return username == USERNAME and password == PASSWORD


def authenticate():
    return jsonify({"status": "Unauthorized"}), 401


def requires_auth(f):
    def decorated(*args, **kwargs):
        auth = request.authorization
        if not auth or not check_auth(auth.username, auth.password):
            return authenticate()
        return f(*args, **kwargs)

    return decorated


def define_routes():
    @app.route(CONFIG["rtls_request_endpoint"], methods=["POST"])
    @requires_auth
    def handle_rtls_message():
        data = request.json
        if RTLS_ADAPTER.publish_message(data):
            return jsonify({"status": "Message published"}), 200
        else:
            return jsonify({"status": "Malformed message"}), 400
            

    @app.route("/", methods=["GET"])
    def handle_debug():
        return "ok!"


def flask_thread():
    context = ssl.SSLContext(ssl.PROTOCOL_TLS)
    context.load_cert_chain(
        keyfile=CONFIG["path_to_key_pem"],
        certfile=CONFIG["path_to_cert_pem"],
        password=CONFIG["pem_password"],
    )
    app.run(host="0.0.0.0", port=CONFIG["port"], ssl_context=context)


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
