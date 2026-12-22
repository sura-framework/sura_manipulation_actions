# Empty global_progress selects the ordinary whole-trajectory STPIK check.
float64[] global_progress
float64 start_progress
float64 maximum_progress
LocalSegment incumbent
float64 incumbent_elapsed
bool explore true
# Normalized geometric advance relative to the global nominal cruising rate.
float64 progress_rate_scale 1.0
float64 horizon 0.5
float64 budget 1.0
float64 retreat_window 0.05
float64 gain 0.5
float64 amplitude 0.2
float64 position_scale 0.1
float64 angle_scale 0.5
float64 recovery_threshold 0.15
float64 improvement 0.02
string[] strategies ['nominal', 'physical_progress', 'axis']
bool adaptive false
float64[] posture_offsets [0.05, 0.1, 0.2]
uint32 random_count 8
uint32 random_seed 0
uint32 combination_count 8
uint32 svd_count 4
uint32 rejoin_periods 0
# State carried between prediction calls within one execution.
string[] strategy_names
uint32[] strategy_successes
string incumbent_strategy
uint32 rejoin_streak
# Configuration, Cartesian, terminal, safety margin, smoothness, exploration,
# manipulability and continuability. Safety margin combines squared preventive
# task deficits and inverse clearance from enabled self-collision tasks.
# A six-element array omits the last two terms.
float64[] weights [1.0, 1.0, 2.0, 0.01, 0.01, 0.01]
# Wall seconds for continuing candidate paths. Zero inherits budget.
float64 visualization_budget 0.0
# Timed references for supervision. The prefix begins at streamed_stamp and
# reaches the decision point at application_offset.
LocalSegment streamed_prefix
builtin_interfaces/Time streamed_stamp
float64 application_offset
LocalSegment global_continuation
bool force_recovery
uint64 visualization_id
float64 blend_time 0.2
# Integration step for prediction rollouts. Recovery admission uses stpik.dt.
float64 dt 0.05
# Recovery mode can persist after the live tracking trigger clears.
bool in_recovery
# Wall seconds for the recovery search. The first rollout and fine replay can finish beyond it.
float64 recovery_budget 1.0
# Empty means full. Applied to geometric progress in local prediction.
string progress_policy
# Accept rollouts that start outside a set-based priority region (not a safety limit)
# while they stay no farther than their start. Once back inside they must remain there.
bool allow_region_recovery false
