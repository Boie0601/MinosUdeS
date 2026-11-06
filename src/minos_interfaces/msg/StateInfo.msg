# kind constants
uint8 KIND_EMERGENCY = 0
uint8 KIND_REFUSED = 1
uint8 KIND_PENDING = 2      # mode request queued, waiting for PLC Start
uint8 KIND_CANCELLED = 3    # pending request cleared (stop, emergency, timeout, cancel)

builtin_interfaces/Time stamp
uint8 kind
string state        # state when the event happened
string requested    # requested state (KIND_REFUSED, KIND_PENDING, KIND_CANCELLED)
string reason       # human-readable cause
