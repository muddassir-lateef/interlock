# Result of evaluating one envelope predicate.

# The predicate does not apply to this action
uint8 NOT_APPLICABLE=0
uint8 PASS=1
uint8 FAIL=2
# Required state was missing or stale. Must be treated as a failure.
uint8 UNKNOWN=3

# Stable identifier, for example "E1"
string rule_id
uint8 status

# Measured value and the limit it was compared with, in SI units.
# NaN where the rule is not a numeric comparison.
float64 measured
float64 limit

# TF frames and state sources that were read
string[] inputs
# Human-readable reason, also returned to the planner for replanning
string reason
