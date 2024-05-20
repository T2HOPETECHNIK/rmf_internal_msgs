import yaml
import json
import requests
from urllib.error import HTTPError

from icecream import ic

import uvicorn


from fastapi import FastAPI

app = FastAPI()


class MockMirRobot:
    def __init__(self):
        status = {
            'mode_id': 7,
            'mission_queue_id': 12345,
            'errors': [],
            'distance_to_next_target': 0.0,
            'battery_percentage': 95.0,
            'map_id': 'L2',
            'mission_text': 'some mission text',
            'state_id': 5,
            'position': {
                'x': 35.759,
                'y': 19.517,
                'orientation': 0.0
            }
        }

        missions = [
            {
                'name': 'rmf_move',
                'guid': 'rmf_move_guid'
            },
            {
                'name': 'rmf_move_to_position',
                'guid': 'rmf_move_to_position_guid'
            },
            {
                'name': 'rmf_dock_and_charge',
                'guid': 'rmf_dock_and_charge_guid'
            },
            {
                'name': 'rmf_follow_line',
                'guid': 'rmf_follow_line_guid'
            },
            {
                'name': 'rmf_localize',
                'guid': 'rmf_localize_guid'
            }
        ]

        maps = {
            'CGH MC Basement 1': 'B1',
            'CGH MC Level 1': 'L1',
            'CGH MC Level 2': 'L2',
            'CGH MC Level 3': 'L3',
            'CGH MC Level 4': 'L4'
        }


        @app.get("/status")
        async def get_status():
            ic(status)
            return status

        @app.get('/missions')
        async def get_missions():
            return missions

        @app.get('/maps')
        async def get_maps():
            return maps

        @app.post('/current_map')
        async def set_map(map_name: str):
            status['map_id'] = map_name

        @app.post('/current_pos')
        async def set_map(x: float, y: float):
            status['position']['x'] = x
            status['position']['y'] = y

if __name__ == "__main__":
    mock_robot = MockMirRobot()

    uvicorn.run(app,
                host='127.0.0.1',
                port=22022)