"""
Social Memory & Interaction Package (Step 2 / Gate 2 foundations):
- reaction_model: Hidden preference profiles & stochastic logistic human reaction generator.
- identity_channel: Realistic BLE/RFID wearable wristband reader with dropout, mis-ID, & conservative fallback.
- encounter_logger: Non-circular online encounter segmentation, observable reaction detection, & doorway constraint tagging.
"""

from .reaction_model import (
    HiddenResidentProfile,
    LogisticReactionConfig,
    LogisticReactionModel,
    ResidentReactionTracker,
    make_profile_from_literature,
)
from .identity_channel import (
    IdentityObservation,
    WristbandChannelConfig,
    WristbandIdentityChannel,
)
from .encounter_logger import (
    EncounterRecord,
    EncounterLoggerConfig,
    OnlineEncounterLogger,
)
from .memory_store import (
    UserContextSemanticRecord,
    UserIdentitySemanticRecord,
    L1EpisodicStore,
    HierarchicalSocialMemory,
)
from .updaters import (
    UpdaterConfig,
    ActionCommand,
    BasePreferencePolicy,
    StaticBaselinePolicy,
    RuleSelfCorrectingUpdater,
    BayesianPreferenceUpdater,
    LLMPreferenceUpdater,
)
from .surrogate_2d import Fast2DSurrogate, SURROGATE_SCENARIOS

__all__ = [
    "HiddenResidentProfile",
    "LogisticReactionConfig",
    "LogisticReactionModel",
    "ResidentReactionTracker",
    "make_profile_from_literature",
    "IdentityObservation",
    "WristbandChannelConfig",
    "WristbandIdentityChannel",
    "EncounterRecord",
    "EncounterLoggerConfig",
    "OnlineEncounterLogger",
    "UserContextSemanticRecord",
    "UserIdentitySemanticRecord",
    "L1EpisodicStore",
    "HierarchicalSocialMemory",
    "UpdaterConfig",
    "ActionCommand",
    "BasePreferencePolicy",
    "StaticBaselinePolicy",
    "RuleSelfCorrectingUpdater",
    "BayesianPreferenceUpdater",
    "LLMPreferenceUpdater",
    "Fast2DSurrogate",
    "SURROGATE_SCENARIOS",
]
