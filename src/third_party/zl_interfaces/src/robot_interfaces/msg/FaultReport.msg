# Node-internal fault report.
# Business nodes only provide the stable fault code, object identifier and on-site fault information.

# Stable seven-character fault code: first three are the system code, last four the error index within that system, e.g. A410001.
string code

# Identifier of the specific object for this fault code, e.g. left_knee; empty if there is no specific object.
string object_id

# Runtime details collected by the node where the fault occurred.
string detail

# System time when this round of the fault first occurred; stays unchanged while the same fault persists.
builtin_interfaces/Time occurred_at
