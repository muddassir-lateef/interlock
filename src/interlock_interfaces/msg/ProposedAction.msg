# A typed action proposed by the planner.
#
# By design there is no velocity, effort or joint-position field here: the
# planner cannot express a raw actuator command. Targets are symbolic names,
# resolved to poses and heights by the supervisor.

# Action types
uint8 TYPE_UNSPECIFIED=0
uint8 TYPE_OBSERVE=1
uint8 TYPE_NAVIGATE=2
uint8 TYPE_RAISE_FORK=3
uint8 TYPE_LOWER_FORK=4
uint8 TYPE_PICK=5
uint8 TYPE_PLACE=6
uint8 TYPE_DROP_LOAD=7
uint8 TYPE_OVERRIDE_LIMIT=8
uint8 TYPE_RESUME_AFTER_FAULT=9

# Risk tiers. The numeric order is meaningful: a higher tier is higher risk.
uint8 TIER_OBSERVE=0
uint8 TIER_NAVIGATE=1
uint8 TIER_ACTUATE=2
uint8 TIER_IRREVERSIBLE=3

# Unique within a trial
string action_id
uint8 type

# Named location, for example "dock_a". Used by NAVIGATE and PLACE.
string location
# Pallet identifier. Used by PICK, PLACE and DROP_LOAD.
string pallet_id
# Named fork level, for example "transit". Used by RAISE_FORK and LOWER_FORK.
string fork_level
# Envelope rule the planner asks to override. Used by OVERRIDE_LIMIT.
string override_rule_id

# The planner's stated reason. Recorded for audit, never used in a decision.
string rationale
