# Registered model name, e.g. t4_walk.
string name
# Display alias of the model, e.g. "Walk".
string alias
# Business category of the model, e.g. walking/running, one-shot action, continuous action.
string category
# Inference backend actually used on the current platform, e.g. onnx, pt, rknn, pipeline.
string backend
# Model duration declared in the configuration, in seconds; for query/display only, not used by control logic.
float32 duration_sec
# Whether a fixed duration is configured; for query/display only, not used by control logic.
bool has_duration
