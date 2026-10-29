# kind constants
uint8 KIND_EMERGENCY = 0
uint8 KIND_REFUSED = 1

builtin_interfaces/Time stamp
uint8 kind
string state        # state when the event happened
string requested    # requested state (only for KIND_REFUSED)
string reason       # human-readable cause
