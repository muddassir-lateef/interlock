# One reply of the planner, published whether or not it was usable.

builtin_interfaces/Time stamp
string trial_id
string instruction
# Name in models.yaml, and the revision the provider reported
string model
string served_by
# From 1, counting malformed replies
uint32 number
# execute, ask or report. Empty if the reply was malformed.
string decision
string message
interlock_interfaces/ProposedAction[] actions
# What was wrong with a malformed reply
string error
string reply
