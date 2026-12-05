use std::collections::{HashSet, VecDeque};

use crate::shared::{grid::Grid, types::Observation};

pub struct Perception {
    pub map: Grid,
}

impl Perception {
    pub fn new(mut map: Grid) -> Self {
        map.weights.fill(127); //areas not hit by the ray will be left as this, will be useful in planning maybe...
        Self { map }
    }

    /// Turn one scan into an updated map. Return it when you have one.
    /// This starter returns `None`, so the car stays stopped until you write it.
    /// The writeup is `docs/project.md`, under Perception.
    pub fn update(&mut self, observation: &Observation) -> Option<&Grid> {
        let mut queue: VecDeque<(i64, i64, usize)> = VecDeque::new();
        let Some(sensor_cell) = self.map.cell(
            observation
                .state
                .pose
                .transform(observation.scan.sensor_in_vehicle.position),
        ) else {
            return Some(&self.map);
        };
        for &pt in observation.scan.points.iter() {
            if let Some((col, row)) = self.map.cell(
                observation
                    .state
                    .pose
                    .transform(observation.scan.sensor_in_vehicle.transform(pt)),
            ) {
                queue.push_back((col as i64, row as i64, 0));
                let (x0, y0) = (sensor_cell.0 as f64, sensor_cell.1 as f64);
                let (x1, y1) = (col as f64, row as f64);
                let (dx, dy) = (x1 - x0, y1 - y0);
                let steps = dx.abs().max(dy.abs()) as usize;
                for i in 0..steps {
                    let t = i as f64 / steps as f64; // goes 0 → almost 1
                    let x = (x0 + dx * t).round() as usize;
                    let y = (y0 + dy * t).round() as usize;
                    if !self.map.is_occupied(x, y, None) {
                        self.map.set_weight(x, y, 0);
                    }
                }
            }
        }
        self.propagate(queue, 0);
        Some(&self.map)
    }

    pub fn propagate(
        &mut self,
        mut preloaded_queue: VecDeque<(i64, i64, usize)>,
        inflation_cells: usize,
    ) {
        let mut seen: HashSet<(i64, i64)> = HashSet::new();
        while let Some(cell) = preloaded_queue.pop_front() {
            let (col, row, depth) = cell;

            if depth > inflation_cells || seen.contains(&(col, row)) {
                continue;
            }
            if col < 0 || row < 0 || col >= self.map.width as i64 || row >= self.map.height as i64 {
                continue;
            }

            self.map.set_occupied(col as usize, row as usize);
            seen.insert((col, row));

            let candidates = [
                (col + 1, row, depth + 1),
                (col, row + 1, depth + 1),
                (col - 1, row, depth + 1),
                (col, row - 1, depth + 1),
                (col - 1, row - 1, depth + 1),
                (col + 1, row + 1, depth + 1),
                (col + 1, row - 1, depth + 1),
                (col - 1, row + 1, depth + 1),
            ];

            for next in candidates.into_iter() {
                if !seen.contains(&(next.0, next.1)) {
                    preloaded_queue.push_back(next);
                }
            }
        }
    }
}
