import argparse
from datetime import datetime, timedelta
import logging
from logging.handlers import RotatingFileHandler
import sys
import time
import requests
import yaml
import json

class KeycloakClient:
    def __init__(
        self,
        config,
        logger
    ):
        self.logger = logger
        inactiveUserConfig = config['inactiveUser']
        keycloak = inactiveUserConfig['keycloak']
        logger.info(f"Configuration file: {keycloak}")
        self.server_url = keycloak['base_url']
        self.realm = keycloak['realm']
        self.client_id = keycloak['client_id']
        self.client_secret = keycloak['client_secret']

    def get_access_token(self):
        response = requests.post(
            f"{self.server_url}/realms/{self.realm}/protocol/openid-connect/token",
            data={
                "client_id": f'{self.client_id}',
                "client_secret": f'{self.client_secret}',
                "grant_type": "client_credentials",
            },
        )

        if response.status_code == 200:
            token_data = response.json()
            return token_data["access_token"]
        else:
            raise Exception(f"Failed to obtain access token: {response.status_code}")


    def check_user_exists(self, username):
        token = self.get_access_token()

        response = requests.get(
            f"{self.server_url}/admin/realms/{self.realm}/users",
            headers={"Authorization": f"Bearer {token}"},
            params={"username": username, "exact": "true"},
        )

        if response.status_code == 200:
            users = response.json()
            return len(users) > 0  # Returns True if user exists
        else:
            raise Exception(
                f"Failed to check user existence: {response.status_code}"
            )

    def get_users(self):
        token = self.get_access_token()

        response = requests.get(
            f"{self.server_url}/admin/realms/{self.realm}/users",
            headers={"Authorization": f"Bearer {token}", "cache-control": "no-cache"},
            params={"first": 0, "max": 3000, "enabled": "true"}
        )
        if response.status_code == 200:
            users = json.loads(response.text)
            print(f'users: loaded')
            return users
        else:
            raise Exception(
                f"Failed to check user existence: {response.status_code}"
            )

    def get_user_events(self, userId):
        token = self.get_access_token()

        response = requests.get(
            f"{self.server_url}/admin/realms/{self.realm}/events",
            headers={"Authorization": f"Bearer {token}"},
            params={"user": f"{userId}"}
        )

        if response.status_code == 200:
            events = response.json()
            return events;
        else:
            raise Exception(
                f"Failed to check user existence: {response.status_code}"
            )

    def get_user_events(self, userId, dateFrom, dateTo):
        token = self.get_access_token()

        response = requests.get(
            f"{self.server_url}/admin/realms/{self.realm}/events",
            headers={"Authorization": f"Bearer {token}"},
            params={"dateFrom": f"{dateFrom}", "dateTo": f"{dateTo}", "user": f"{userId}"}
        )

        if response.status_code == 200:
            events = response.json()
            return events;
        else:
            raise Exception(
                f"Failed to check user existence: {response.status_code}"
            )

    def get_user_groups(self, userId):
        token = self.get_access_token()

        response = requests.get(
            f"{self.server_url}/admin/realms/{self.realm}/users/{userId}/groups",
            headers={"Authorization": f"Bearer {token}"}
        )

        if response.status_code == 200:
            userGroups = response.json()
            return userGroups
        else:
            raise Exception(
                f"Failed to check user existence: {response.status_code}"
            )

    def get_user_id(self, username):
        token = self.get_access_token()

        response = requests.get(
            f"{self.server_url}/admin/realms/{self.realm}/users",
            headers={"Authorization": f"Bearer {token}"},
            params={"username": username, "exact": "true"},
        )

        if response.status_code == 200:
            users = response.json()
            if len(users) > 0:   # Returns True if user exists
                return users[0]['id'];
            else:
                return ''
        else:
            raise Exception(
                f"Failed to check user existence: {response.status_code}"
            )

    def remove_user_from_group(self, userId, groupId):
        token = self.get_access_token()

        response = requests.delete(
            f"{self.server_url}/admin/realms/{self.realm}/users/{userId}/groups/{groupId}",
            headers={"Authorization": f"Bearer {token}"}
        )

        if response.status_code == 204:
            return True
        else:
            return False

def initLogger():
    logging.basicConfig(
        level=logging.INFO,
        format='%(asctime)s.%(msecs)03d %(levelname)s %(module)s - %(funcName)s: %(message)s',
        datefmt='%Y-%m-%d %H:%M:%S',
    )

    logger = logging.getLogger('Inactive user monitor')

    handler = RotatingFileHandler('Inactive_user_monitor.log', maxBytes=2000000, backupCount=10)
    logger.addHandler(handler)
    return logger

# main entry point
def main(argv=sys.argv):

    try:
        parser = argparse.ArgumentParser(
        prog="cgh_inactive_user_handle",
        description="Configure and run the inactive user handle")

        logger = initLogger()

        parser.add_argument("-c", "--config_file", type=str, required=True,
                            help="Path to the config.yaml file")
        args = parser.parse_args(argv[1:])

        logger.info(f"Starting inactive user handle")

        with open(args.config_file, "r") as f:
            config = yaml.safe_load(f)
        print('loaded yaml file')
        daysDiff = config['inactiveUser']['inactive_days']
        checkDuration = config['inactiveUser']['duration']
        deleteUser = config['inactiveUser']['deleteUser']

        client = KeycloakClient(config, logger)
        users = client.get_users()
        logger.info('getting user done')
        dtNow = datetime.now() + timedelta(2)
        dayStart =  datetime.now() - timedelta(days=daysDiff)
        dateTo= str(dtNow)[:10]
        dateFrom = str(dayStart)[:10]
        print('next')
        # Print the local datetime
        logger.info(f"From: {dateFrom} to {dateTo}")

        while True:
            logger.info(f"Checking inactive user at time: {dtNow}")
            count = 0
            for user in users:
                userId = user["id"]
                userName = user["username"]
                count = count + 1
                #logger.info(user)
                #logger.info(f'{userName} checked')
                userGroups = client.get_user_groups(userId)
                for group in userGroups:
                    groupName = group["name"]
                    logger.info(f"{groupName} for {userName}")
                    userEvents = client.get_user_events(userId, dateFrom, dateTo)
                    logger.info(f'User {count}: {userName} has {len(userEvents)} events from {dateFrom} to {dateTo}')
                    if len(userEvents) == 0:
                        groupId = group["id"]
                        groupName = group["name"]
                        #logger.info(group)
                        # remove target user form group
                        if deleteUser:
                            result = client.remove_user_from_group(userId, groupId)
                            #result = "Nothing "
                            logger.info(f"Deactivated user {userName} from {groupName}: {result}")
                        else:
                            logger.info(f"To Remove user {userName} from {groupName}");
                time.sleep(0.01)
            duration = checkDuration * 60 * 60
            logger.info(f"Sleeping for {checkDuration} hr = {duration} s for the next check");
            time.sleep(duration)
    except KeyboardInterrupt:
        logger.warning("Keyboard interrupt received")

    except Exception as e:
        logger.error(f'Exception happened {e}')


if __name__ == '__main__':
    main(sys.argv)
