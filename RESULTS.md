## General Overview

1. Perception:
    - lidar scans are recived from the zenoh sim router.
    - scan hits are provided as a list of points relative to the mounted scanner on the car.
    - we are given the position of the car in the 'world' and also the relative position of the sensor on the car.
    - given this information, we use the given transformation method to get the global postion of the sensor.
    - using this global postion, we can get an accurate world reading of the given hits.
    - from there we cast a ray from the sensor to the hit point and mark anything along the way as an open tile.
    - by default tiles are marked as unknown with 127, so they can be identified as unknown while also allowing pathfinding to stay easy.

2. Planning
    - The algorithim I chose to experiment with is a derivative of A* called Hybrid A* meant to constrain the car to its actual physical limitations, like turn radius and wheel base.
    - This results in a smooth path the car can acutally follow.
    - One customization I made was adding cost to a node that veers too close to an obstacle. This showed dramatic improvement in terms of car saftey compared to without. 
    - The final addition I made to improve this algorithim(although this implementation remains far from optimized) is to cache paths and reduce the work on a cache hit to a simple scan over the cached path to find where the car is now and then check if its within radius of an obstacle. Not an offical measurement, but possibly greater than 100x speedup on cache hits, and also smooths path.

3. Controls
    - I used a simple implementation of pure pursuit that is standard except for in two key areas. 
    - When the steering angle exceeds 80% of the car's max steering angle, the speed is decreased (0.2× max speed instead of 0.5×), so it slows down on tight turns and goes faster when the steering angle is smaller.
    - The second difference is that instead of solving for the intersection btwn the imaginary circle the car drives on and the actual path, my implementation uses segments and a decrement type function to approximate the intersection and find nearest point. 

## Verification & Test Results

- `cargo fmt --check` — passed
- `cargo clippy --locked --all-targets -- -D warnings` — passed (0 warnings)
- `cargo test --locked` — passed (14 passed, 0 failed; 11 ignored)
  - Unit tests (`src/lib.rs`): 4 passed
  - `tests/infrastructure.rs`: 6 passed
  - `tests/integration.rs`: 1 passed (`offline_modes_work_before_student_algorithms`)
  - `tests/perception/main.rs`: 1 passed (`observation_join_is_capture_exact_and_latest_only`)
  - `tests/protocol.rs`: 2 passed
- `cargo test --test perception -- --ignored` — 1 passed, 0 failed (`rotated_mount_duplicate_hits_and_empty_scans`)
- `cargo test --test planning -- --ignored` — 2 passed, 0 failed (`reachable_courses_produce_valid_paths`, `blocked_goal_returns_none`)
- `cargo test --test controls -- --ignored` — 1 passed, 0 failed (`empty_path_stops_and_steering_corrects_both_sides`)
- `cargo test --test wiring -- --ignored` — 3 passed, 0 failed (with simulator running)
- `cargo run -- autonomous` — goal reached (`goal distance: 0.16 m`, `t = 17.8s`, run `results/autonomous-1796804126978436000`)

## Failure + Resolution

- Initially, my implementation of Hybrid A* was veering too close to obstacles and not leaving itself enough time to replan out of the ditch it dug for itself. 
- The way I uncovered this issue was through the use of the lovely simulator provided.
- I tried running it several times in sim, and found that the result was an issue with my code as it persisted over several runs and wasn't a one off issue.
- My solution was progressively adding more cost to nodes near obstacles until the car had enough incentive to avoid obstacles by a safe margin. 


## Another Week

- Given another week, I would investigate general optimizations to Hybrid A*. These include pruning and straight-shot early exits, but are not limited to only those. 
- I would also try and experiment with a more advanced controls algorithim like MPC. 
- I woudl also like to expand perception to be more complex and hold more information for planning to work with. 
