"""Client protocol and archived Plan 5 identities. No simulator implementation."""
from pathlib import Path
import re

BASE = Path("/srv/zjs-dev/runtime/autoracer-20261216")
SESSIONS = BASE.parent / "carmaker-recovery-20261113"
ROOT = BASE / "managed"
# The installed product declares its capabilities even without a Git checkout.
PIX_EXPERIMENT = False
PIX_FILES = (
    "src/core/autoracer_control/include/autoracer_control/feedback.hpp",
    "src/core/autoracer_control/include/autoracer_control/reference.hpp",
    "src/core/autoracer_control/include/autoracer_control/tracking.hpp",
    "src/core/autoracer_localization/autoracer_localization/online.py",
    "src/core/autoracer_localization/include/autoracer_localization/pose_filter.hpp",
    "src/core/autoracer_localization/include/autoracer_localization/selection.hpp",
    "src/core/autoracer_planning/autoracer_planning/racing.py",
)
PROFILE = "tm99-racing" if PIX_EXPERIMENT else "standard"
STANDARD_BUNDLE = "4546cb08a936897161b9f0f3eb65d90fc1293cf79b983823199918259e1c4125"
RACING_BUNDLE = "9ee91c0f2caf28de388ce1f042b28f9ce875c29cc74a1d41bda40a7448c0fb97"
BUNDLE = RACING_BUNDLE if PIX_EXPERIMENT else STANDARD_BUNDLE
RELEASE = BASE / ("release-" + BUNDLE[:16])
TEST = "AutoracerRace_TM99_Downhill_Full_Hooke2Pandar40_V1"
MAP = "tm99_uphill_official_axes_corrected_propagated_20260716"
COURSE = "tm99_downhill_full_0000_10650_race_competition_v56_v12geometry_two_heading_repairs"
ROAD = RELEASE / "product/courses" / COURSE / "road_extents.csv"
ROAD_SHA = "3a0689fc0e2b8d28ca1ab1fc0dc8590106008964a38821e4e5145cf5741018e2"
PRE_SPLIT_ASSETS = "bed4d85fa24ba38d1dddb213628d3dfb8197b71548a45cce906c8702e3654606"
ASSETS_SHA = "e7135f5fc8e301ecc92080a43e20117bdd8cf8eaa89197a6251854c24491108d"
# Historical fingerprints are accepted only when reading matching archived attempts.
REPORT_ASSETS = {
    STANDARD_BUNDLE: ASSETS_SHA,
    RACING_BUNDLE: ASSETS_SHA,
    "eedfb3ffcd10eb731caf591ec61c58720e30c6687db00cd484712497e694e6a5": PRE_SPLIT_ASSETS,
    "4f2ec35fceb483ce25d96539c6a4fd65460eaf5ab9ce0f23f7c631f66e026e9d": PRE_SPLIT_ASSETS,
    "b450b1ad5fd98106ec3c0351792a358b88602518bfaafa6d98df2916da51207c":
        "bed4d85fa24ba38d1dddb213628d3dfb8197b71548a45cce906c8702e3654606",
    "5b4fb0f59f156dab4226f5052b2e82e1510e5fa2c69a33faad76d0f00448f2c8":
        "73032440b05ab42d1d770f722ce1b92e6420a5d310406a89c0a91bf2824693cf",
    "757b1078eec61848c8f8ea29ab614fee060495dde57f6e3e00fa5440a6102055":
        "4c3964cc75c322559c8a4df441ef86c1251c013dad13cb7767313063e9155109",
    "8cbee6388d5ad199b6108d23141f3b483acfee194766a5905fc34c97c7d183d9":
        "4c3964cc75c322559c8a4df441ef86c1251c013dad13cb7767313063e9155109",
    "40d7f0535cf9128d32285edb0100d8b178cac2f894c091aa0b310e770b8d7b96":
        "4c3964cc75c322559c8a4df441ef86c1251c013dad13cb7767313063e9155109",
    "f25ca2d0650350da96e06f7389df4cc68642ceb873011f4f8eab2a65735d563f":
        "63359dc38a11605f99fede96d88e81ea2ec3ad4c5bf84f04b6e204f7a605fc22",
    "3c96739be158147af6eb76651364d75432d2a5e390e93d6782ef47c53930f989":
        "7c4a9162927da8ebedd3c56141357419bc318839c74a9496733de7246cf5dd69",
    "62056f973d4ca3134a848ea7502612fb3326a3b0ce0484b5e93e95a4aa627415":
        "83915af9653bd4864d9014a23eef98bde80c5bbf18250a20af91f2e2ad44238e",
}
# (planning limit in m/s, forward acceleration ceiling in m/s²)
PROFILES = {"course": (100.0, 4.0), "cap15": (15.0, 4.0), "cap10": (10.0, 4.0),
            "gentle10": (10.0, 1.5), "gentle9_4": (9.4, 1.5)}
LIMITS = {key: values[0] for key, values in PROFILES.items()}
CHOICES = dict(vehicle=("hooke2-pandar40",), route=("tm99-downhill",),
               localization=("fusion", "ndt-only"), profile=tuple(LIMITS), scope=("smoke", "full"))
ACTIVE = ("starting", "running", "stopping", "collecting")
SESSION = re.compile(r"session-\d{8}T\d{12}Z")
TICKET = re.compile(r"[a-f0-9]{32}")
PROGRESS = re.compile(rb"Vehicle progress: sim_time=([0-9.]+) road_s=[^ ]+ lateral_t=[^ ]+ distance=([0-9.]+) speed=([0-9.-]+) on_road=[01] roadeval_ok=[01]")


def valid(config):
    return (isinstance(config, dict) and config.keys() == CHOICES.keys()
            and all(config[k] in opts for k, opts in CHOICES.items()))
