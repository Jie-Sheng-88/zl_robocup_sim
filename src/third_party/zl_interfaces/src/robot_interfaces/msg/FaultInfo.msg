# Standard fault information that the App can consume directly.

# Stable seven-character fault code: first three are the system code, last four the error index within that system, e.g. A410001.
string code

# Readable name of the system the fault belongs to, looked up from the system table by the first three characters of code.
string system_name

# Fault level: LOW, MEDIUM or HIGH.
string level

# Stable Chinese description from the fault-code dictionary.
string description

# Runtime details provided by the location where the fault occurred.
string detail

# Time (UTC+8) when this round of the fault first occurred, format YYYY-MM-DD HH:MM:SS.mmm.
string occurred_at
