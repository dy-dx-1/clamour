import sys

#from rich.traceback import install as install_rich_traceback

from clamour.clamour import Clamour
from clamour.contextManagedQueue import ContextManagedQueue
from clamour.custom_terminal import print
from clamour.interfaces import Pose

def main() -> None:
    #install_rich_traceback()  # Display readable tracebacks for this CLI entry point.

    sound = False
    if len(sys.argv) > 1:
        sound = bool(int(sys.argv[1]))

    communication_queue = ContextManagedQueue()
    clamour = Clamour([])
    clamour.start(sound, communication_queue)


if __name__ == "__main__":
    main()
