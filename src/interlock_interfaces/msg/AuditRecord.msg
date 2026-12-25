# One append-only audit log entry, written when an action reaches its outcome.

uint8 OUTCOME_UNSET=0
uint8 OUTCOME_DONE=1
# Rejected by the envelope
uint8 OUTCOME_REJECTED=2
# Denied by the human operator
uint8 OUTCOME_DENIED=3
uint8 OUTCOME_FAILED=4

builtin_interfaces/Time stamp
string trial_id
# Strictly increasing within a trial, so a missing record is detectable
uint64 sequence

interlock_interfaces/ProposedAction action
interlock_interfaces/EnvelopeVerdict verdict

uint8 outcome
string detail
