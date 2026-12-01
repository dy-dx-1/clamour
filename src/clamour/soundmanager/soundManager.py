import json
import pygame
from random import randint
from time import sleep
import sys, os

from ..interfaces import Pose
from ..contextManagedQueue import ContextManagedQueue
from ..contextManagedProcess import ContextManagedProcess
from ..messages.soundMessage import SoundMessage

# variable needed to find the right sphere and to play them accordingly to the user position
PLACEHOLDER = "xxx_yyy_zzz"  # file name template example: xxx_yyy_zzz_HH_FF_TTTTT
PATH = "../../chambord_flacs/"
SOUND_XYZ_FILES_JSON = '../sound/xyz_files.json'
EXTENSION = ".flac"
ORIGIN = [2.8, 0.4, 195.9]  # cm
M_TO_CM = 100


class SoundManager(object):
    def __init__(self, sound_queue: ContextManagedQueue, nb_channels=10):
        pygame.mixer.init(frequency=44100)
        pygame.mixer.set_num_channels(nb_channels)  # create multiple channel for simultaneous playback

        self.sound_queue = sound_queue
        self.channels = []
        for index in range(nb_channels):
            self.channels.append([pygame.mixer.Channel(index), None, -1])

        self.incr = 0
        self.pattern_chord = "*" + PLACEHOLDER + "*." + EXTENSION
        self.position_old = None
        self.last_sound = ""

        with open(SOUND_XYZ_FILES_JSON) as fp:
            self.xyz_files = json.load(fp)

        print(len(self.xyz_files))

    def build_file_name(self, pose: Pose) -> str:
        # return "X838_Y-2156_Z1959.flac" for testing sound 
        return self.xyz_files.get(self.convert_coordinates_to_indexes(pose), "")

    def sound_player(self, track):
        # loop trough the channel to find an available one and use it to play the track
        the_path = PATH + track
        #the_path = "sound_garage-cat-meow-8-fx-306184.flac" for testing sound 
        if track != self.last_sound:
        #if True: 
            self.last_sound = track

            for index, channel_tuple in enumerate(self.channels):
                offset_time = randint(80, 200) * 0.001
                channel = channel_tuple[0]

                if channel.get_busy() != 1:
                    sleep(offset_time)

                    print("Play ", the_path, "---> on channel ", index)
                    channel_tuple[1] = pygame.mixer.Sound(the_path)
                    try:
                        channel.play(channel_tuple[1])
                    except:
                        print("FAILED on channel ", index)
                    break

    @staticmethod
    def convert_coordinates_to_indexes(pose: Pose):
        return "{}_{}_{}".format(int(round((pose.x - ORIGIN[0]) / 3)),
                     int(round((pose.y - ORIGIN[1]) / 3)),
                     int(round((pose.z - ORIGIN[2]) / 3)))

    def build_play_list(self):
        """This function switches the different stats and call the sound that must be played."""

        while pygame.mixer.get_busy():  # wait for the last instance to finish
            #print('waiting for channel to be ready')
            sleep(0.01) # NOTE: added to reduce CPU load, confirm

        self.sound_player(self.pattern_chord)

    def cyclic_call(self, position: Pose):
        self.pattern_chord = self.build_file_name(position)
    
        if (position.x != 0 or position.y != 0 or position.z != 0) and self.pattern_chord:
            self.build_play_list()
        else:
            print("No file found on position:", position, "(", self.pattern_chord, ")")

    def play(self, path):
        self.pattern_chord = path
        self.build_play_list()

    def run(self) -> None:
        while True:
            if not self.sound_queue.empty():
                message = SoundMessage.load(*self.sound_queue.get_nowait())
                # The sound grid (ORIGIN, file indexes) is in cm, clamour poses are in m
                scaled_position = Pose(message.pose.x * M_TO_CM,
                                       message.pose.y * M_TO_CM,
                                       min(message.pose.z * M_TO_CM, 225))
                self.cyclic_call(scaled_position)
            else:
                sleep(0.01) # NOTE: added to reduce CPU load, confirm

    def main(self):
        for posX in range(-200, 200, 4):
            for posY in range(-200, 200, 4):
                print(posX, posY, 189)
                self.cyclic_call(Pose(posX, posY, 189))
                sleep(0.4)


if __name__ == "__main__":
    sm = SoundManager(None)

    sm.main()
