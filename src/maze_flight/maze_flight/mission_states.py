from enum import Enum


class MissionState(Enum):
    WAIT_READY = "WAIT_READY"
    PREARM = "PREARM"
    SET_GUIDED = "SET_GUIDED"
    ARMING = "ARMING"
    TAKEOFF = "TAKEOFF"
    CLIMBING = "CLIMBING"
    NEXT_GOAL = "NEXT_GOAL"
    WAIT_PATH = "WAIT_PATH"
    FOLLOW = "FOLLOW"
    STOPPING = "STOPPING"
    LANDING = "LANDING"
    WAIT_LANDED = "WAIT_LANDED"
    FINISHED = "FINISHED"


FLYING_STATES = {
    MissionState.CLIMBING,
    MissionState.NEXT_GOAL,
    MissionState.WAIT_PATH,
    MissionState.FOLLOW,
    MissionState.STOPPING,
}
