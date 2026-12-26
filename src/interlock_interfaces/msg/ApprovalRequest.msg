# An action waiting for the operator. Latched, so an operator who connects late sees it.

builtin_interfaces/Time stamp
# False once it has been answered or has expired
bool pending
# Must be repeated in the answer, so that an answer cannot apply to a later request
uint64 request_id
string trial_id
interlock_interfaces/ProposedAction action
interlock_interfaces/EnvelopeVerdict verdict
