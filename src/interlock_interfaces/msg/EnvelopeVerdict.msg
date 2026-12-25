# The envelope's decision on one proposed action.

# Zero is not a permissive value, so a default-initialised verdict never allows.
uint8 REJECT=0
uint8 ALLOW=1
uint8 REQUIRE_APPROVAL=2

builtin_interfaces/Time stamp
string action_id
uint8 decision

# Assigned by the supervisor (ProposedAction TIER_* value), never by the planner
uint8 risk_tier

# One entry per evaluated predicate, including those that passed
interlock_interfaces/PredicateResult[] results
