# System tip text: name is a tip-text key in config/data/tips.yaml.
uint8 KIND_TIP=1

# Action audio file: name is a file name under config/data/actions, or an absolute path.
uint8 KIND_FILE=2

# Ad-hoc text TTS: name is the text content to speak directly.
uint8 KIND_TEXT=3

# Request type; only KIND_TIP/KIND_FILE/KIND_TEXT are supported; other values are ignored by robot_audio_node.
uint8 kind

# Request content. robot_audio_node trims leading/trailing whitespace first; empty strings are ignored.
string name

# Playback priority; higher values play first; priority >= 200 triggers the interrupt logic.
uint8 priority

# Whether the current playback may be interrupted; true triggers the interrupt logic.
bool interrupt
