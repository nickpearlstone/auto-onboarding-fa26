use crate::shared::{
    grid::Grid,
    types::{Path, Point2, Pose2, VehicleState},
};

use std::cmp::Reverse;
use std::collections::{BinaryHeap, HashMap, HashSet};

type Key = (usize, usize, usize); // (col, row, θ_bin)
const HEADING_BINS: usize = 72;

fn key(map: &Grid, pose: Pose2) -> Option<Key> {
    let (col, row) = map.cell(pose.position)?;
    let slice_width_deg = (360 / HEADING_BINS) as f64;
    let mut deg = pose.yaw_rad.to_degrees();
    if deg < 0.0 {
        deg += 360.0;
    }
    Some((
        col,
        row,
        (deg / slice_width_deg).floor() as usize % HEADING_BINS,
    ))
}

fn drive(map: &Grid, start: Pose2, steer: f64, wheelbase: f64, clearance: f64) -> Option<Pose2> {
    let ds = 0.05;
    let mut pose = start;
    for _ in 0..3 {
        let prev = pose.position;
        pose.position.x += ds * pose.yaw_rad.cos();
        pose.position.y += ds * pose.yaw_rad.sin();
        pose.yaw_rad += ds / wheelbase * steer.tan();
        //test the partial segment
        if !map.segment_clear(prev, pose.position, clearance) {
            return None;
        }
    }
    // test the chord
    if !map.segment_clear(start.position, pose.position, clearance) {
        return None;
    }
    Some(pose)
}

fn get_h(pose: Pose2, goal: Point2) -> usize {
    let dx = (pose.position.x - goal.x).abs();
    let dy = (pose.position.y - goal.y).abs();
    //to be able to sort in the min heap, need to not use f64, thus storing as millis gives us ints
    (((dx.powi(2) + dy.powi(2)).sqrt() * 1000.0).floor() * 1.5) as usize
}

fn get_neighbors(
    map: &Grid,
    pose: Pose2,
    max_steer: f64,
    wheelbase: f64,
    clearance: f64,
) -> Vec<Pose2> {
    let steering_angles = [
        max_steer,
        max_steer / 2.0,
        0.0,
        -max_steer / 2.0,
        -max_steer,
    ];
    let mut neighbors: Vec<Pose2> = Vec::new();
    for angle in steering_angles {
        if let Some(canidate) = drive(map, pose, angle, wheelbase, clearance) {
            neighbors.push(canidate);
        }
    }
    neighbors
}

/* usize is used for all of these fields because all grid access should be done with positive integers,
and for simplification I will be using 14 and 10 for diagonals and straight pathing respectively,
so g and h shouldn't cause any issues.*/
#[derive(Ord, PartialOrd, Eq, PartialEq)]
struct Node {
    f: usize,
    key: Key,
    g: usize,
}

pub struct Planner {
    pub wheelbase_m: f64,
    pub max_steering_rad: f64,
    pub cached_path: Option<Path>,
}

impl Default for Planner {
    fn default() -> Self {
        Self {
            wheelbase_m: 0.18688,
            max_steering_rad: 0.349066,
            cached_path: None,
        }
    }
}

impl Planner {
    /// A route from the car to `goal`, or `None` if there is no way through.
    /// `clearance_m` is the circle from `VehicleSpec::clearance_m`.
    /// `goal_tolerance_m` is how close the last point has to be to the goal.
    /// A waypoint has to pass `Grid::clear(point, clearance_m)`. A step has to pass
    /// `Grid::segment_clear` at that same radius. `blocked` is only the cell cutoff.
    /// `validate_path` returns an error, not "no path", when clearance fails.
    /// This starter always returns `None`. See Planning in `docs/project.md`.
    pub fn new() -> Self {
        Self::default()
    }

    pub fn plan(
        &mut self,
        map: &Grid,
        state: &VehicleState,
        goal: Point2,
        clearance_m: f64,
        goal_tolerance_m: f64,
    ) -> Option<Path> {

        if let Some(cached) = &self.cached_path {
            if !cached.is_empty() {
                let start = state.pose.position;
                let mut closest_idx = 0;
                let mut closest_dist = f64::INFINITY;
                for (i, pt) in cached.iter().enumerate() {
                    let d = pt.distance(start);
                    if d < closest_dist {
                        closest_dist = d;
                        closest_idx = i;
                    }
                }

                let remaining = &cached[closest_idx..];
                if crate::planning::validation::validate_path(
                    map,
                    remaining,
                    start,
                    goal,
                    clearance_m,
                    goal_tolerance_m,
                )
                .is_ok()
                {
                    let trimmed = remaining.to_vec();
                    self.cached_path = Some(trimmed.clone());
                    return Some(trimmed);
                }
            }
        }


        //setup
        let mut opened: BinaryHeap<Reverse<Node>> = BinaryHeap::new();

        let mut closed: HashSet<Key> = HashSet::new();

        let mut cheapest_found: HashMap<Key, usize> = HashMap::new();

        let mut came_from: HashMap<Key, Key> = HashMap::new();

        let mut poses: HashMap<Key, Pose2> = HashMap::new();

        let start_key = key(map, state.pose)?;
        poses.insert(start_key, state.pose);

        //add start cell, but need correct priority
        //f = h+g, we have h, need distance from the start, which should be 0
        opened.push(Reverse(Node {
            f: get_h(state.pose, goal),
            key: start_key,
            g: 0,
        }));

        cheapest_found.insert(start_key, 0);

        while !opened.is_empty() {
            let current = opened.pop()?;
            if closed.contains(&current.0.key) {
                continue;
            }

            let current_pose = *poses.get(&current.0.key)?;

            if current_pose.position.distance(goal) <= goal_tolerance_m {
                let mut path: Path = Path::new();
                let mut path_current = current.0.key;
                //these asterisks need to be taken a look at
                //keep going through the previoius nodes, until u have a path to the start node
                while path_current != start_key {
                    path.push(poses.get(&path_current)?.position);
                    path_current = *came_from.get(&path_current)?
                }
                //add the starting cell after the loop
                path.push(state.pose.position);
                path.reverse();
                self.cached_path = Some(path.clone());
                return Some(path);
            }
            closed.insert(current.0.key);

            let neighbors = get_neighbors(
                map,
                current_pose,
                self.max_steering_rad,
                self.wheelbase_m,
                clearance_m,
            );
            let current_g = current.0.g;
            for &neighbor_pose in &neighbors {
                if let Some(neighbor_key) = key(map, neighbor_pose) {
                    if neighbor_key != current.0.key {
                        let mut new_g = current_g + 150;
                        //costs extra if this pose is within 15 cm beyond the required clearance
                        if !map.clear(neighbor_pose.position, clearance_m + 0.15) {
                            new_g += 1000;
                        }
                        if new_g
                            < cheapest_found
                                .get(&neighbor_key)
                                .copied()
                                .unwrap_or(usize::MAX)
                        {
                            cheapest_found.insert(neighbor_key, new_g);
                            came_from.insert(neighbor_key, current.0.key);
                            poses.insert(neighbor_key, neighbor_pose);
                            opened.push(Reverse(Node {
                                f: new_g + get_h(neighbor_pose, goal),
                                key: neighbor_key,
                                g: new_g,
                            }));
                        }
                    }
                }
            }
        }
        self.cached_path = None;
        None
    }
}
