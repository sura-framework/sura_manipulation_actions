# Rendezvous with the predictive reference stream. id=0 means idle.
uint64 id
float64 trigger_progress
bool finished
# True when state was changed, including a partial application.
bool applied
# Additional wall-time budget for settling before capture (zero in absolute mode).
float64 settle_timeout
