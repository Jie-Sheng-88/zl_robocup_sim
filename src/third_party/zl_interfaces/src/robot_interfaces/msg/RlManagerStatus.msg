# RL manager node status.
# Published periodically by robot_rl_manager so robot_state can tell whether the RL model is ready.

# Standard header; stamp is the status generation time.
std_msgs/Header header

# Whether the RL manager node is online.
bool online
# Whether the current active model has been successfully loaded into the backend.
bool model_loaded
# Whether the current policy backend is ready and usable for inference.
bool model_ready
# Whether an inference cycle is currently running.
bool inference_active
# Whether the most recent inference or command construction produced an error.
bool inference_error

# Name of the current active model, e.g. stand, walk.
string active_model
# Name of the model currently requested to switch to; may be empty when there is no switch request.
string requested_model
# Type of the current active model, e.g. onnx, torchscript, mock.
string model_type
# Module path of the current policy backend.
string policy_backend
# Whether the current model's ankle joints are in serial space (true) or parallel space (false). robot_control uses this for P2S conversion on the state path.
bool ankle_in_series

# Target model inference frequency, in Hz.
float32 inference_frequency_hz
# Publish frequency of RL candidate joint commands, in Hz.
float32 command_publish_frequency_hz
# RL status publish frequency, in Hz.
float32 status_publish_frequency_hz
# Duration of the most recent inference, in ms.
float32 last_inference_latency_ms

# Whether the current IMU input is usable for inference.
bool imu_ready
# Age of the most recent IMU input, in s; -1 when unknown or disabled.
float32 imu_age_sec
# Names of required inputs missing from the current policy adapter, e.g. imu.
string[] missing_inputs

# Most recent main error message; empty when there is no error.
string error_message
