import os
import csv
import math
from .room import Room
from ..custom_terminal import print

CM_TO_M = 0.01

class RoomLoader:
    @staticmethod
    def load_rooms_from_csv() -> list:
        print("RoomLoader.load_rooms_from_csv: loading rooms", 'info', 'gen') 
        with open(os.path.join(os.path.dirname(__file__), 'chambord_rooms.csv')) as r:
            reader = csv.reader(r, delimiter=',')
            next(reader)  # We don't want to read the header, so we skip it
            return [RoomLoader.create_room(room) for room in reader]

    @staticmethod
    def create_room(room_data: list) -> Room:
        """The CSV is in cm; rooms are built in m like the rest of clamour."""
        label = room_data[0]
        x = int(room_data[5]) * CM_TO_M
        y = int(room_data[6]) * CM_TO_M
        x_lim = (int(room_data[3]) * CM_TO_M, int(room_data[3]) * CM_TO_M)
        y_lim = (int(room_data[4]) * CM_TO_M, int(room_data[4]) * CM_TO_M)
        theta = RoomLoader.orientation_from_corners(room_data[7:])
        neighbors = list(room_data[-1].split(','))

        return Room(label, neighbors, x, y, x_lim, y_lim, theta)

    @staticmethod
    def orientation_from_corners(corners: list) -> float:
        diff_x = int(corners[2]) - int(corners[4])
        diff_y = int(corners[3]) - int(corners[5])
        if diff_x == 0.0:
            return 0.0
        else:
            return math.atan2(diff_y, diff_x)
