use mapf::{
    algorithm::{
        path::{DecisionRange, MetaTrajectory},
        AStarConnect, SearchStatus,
    },
    domain::{Configurable, Cost},
    graph::{occupancy::Cell, SharedGraph, SimpleGraph},
    motion::{
        have_conflict,
        r2::{Point, Positioned, WaypointR2},
        se2::{DifferentialDriveLineFollow, GoalSE2, Orientation, StartSE2, WaypointSE2},
        trajectory::TrajectoryIter,
        BoundingBox, CcbsConstraint, CcbsEnvironment, CircularProfile, Duration,
        DynamicCircularObstacle, DynamicEnvironment, TimePoint, Timed, TravelEffortCost,
    },
    negotiation::{negotiate, Agent as RmfAgent, Scenario as RmfScenario},
    planner::{halt::QueueLengthLimit, Planner},
    premade::{SippSE2, StateSippSE2},
};
use serde::{Deserialize, Serialize};
use std::{
    cmp::Ordering,
    collections::{BTreeMap, HashMap},
    fs,
    path::{Path, PathBuf},
    sync::Arc,
    time::Instant,
};

type NavMetaTrajectory = MetaTrajectory<WaypointSE2, StateSippSE2<usize>>;

// ---------------------------------------------------------------------------
// Polygonal Navigation Graph
// ---------------------------------------------------------------------------

#[derive(Serialize, Deserialize, Clone, Debug)]
struct Polygon {
    vertices: Vec<(f64, f64)>,
    centroid: (f64, f64),
}

impl Polygon {
    fn from_vertices(vertices: Vec<(f64, f64)>) -> Self {
        let centroid = compute_centroid(&vertices);
        Self { vertices, centroid }
    }

    fn bounds(&self) -> Option<((f64, f64), (f64, f64))> {
        let mut iter = self.vertices.iter();
        let &(x0, y0) = iter.next()?;
        let (mut min_x, mut min_y, mut max_x, mut max_y) = (x0, y0, x0, y0);
        for &(x, y) in iter {
            min_x = min_x.min(x);
            min_y = min_y.min(y);
            max_x = max_x.max(x);
            max_y = max_y.max(y);
        }
        Some(((min_x, min_y), (max_x, max_y)))
    }

    /// Returns true if `(px, py)` lies inside or on the boundary of this polygon.
    fn contains_point(&self, px: f64, py: f64) -> bool {
        let n = self.vertices.len();
        if n < 3 {
            return false;
        }
        const EPS: f64 = 1e-6;

        // Boundary check so shared edges between adjacent polygons are treated as free space.
        for i in 0..n {
            let (x1, y1) = self.vertices[i];
            let (x2, y2) = self.vertices[(i + 1) % n];
            if point_segment_dist_sq(px, py, x1, y1, x2, y2) <= EPS * EPS {
                return true;
            }
        }

        // Standard ray-casting test.
        let mut inside = false;
        let mut j = n - 1;
        for i in 0..n {
            let (xi, yi) = self.vertices[i];
            let (xj, yj) = self.vertices[j];
            let intersects =
                ((yi > py) != (yj > py)) && (px < (xj - xi) * (py - yi) / (yj - yi) + xi);
            if intersects {
                inside = !inside;
            }
            j = i;
        }
        inside
    }
}

fn compute_centroid(vertices: &[(f64, f64)]) -> (f64, f64) {
    let n = vertices.len();
    if n == 0 {
        return (0.0, 0.0);
    }
    let mut area2 = 0.0;
    let mut cx = 0.0;
    let mut cy = 0.0;
    for i in 0..n {
        let (x0, y0) = vertices[i];
        let (x1, y1) = vertices[(i + 1) % n];
        let cross = x0 * y1 - x1 * y0;
        area2 += cross;
        cx += (x0 + x1) * cross;
        cy += (y0 + y1) * cross;
    }
    if area2.abs() > 1e-12 {
        (cx / (3.0 * area2), cy / (3.0 * area2))
    } else {
        let (sx, sy) = vertices
            .iter()
            .fold((0.0, 0.0), |(ax, ay), &(x, y)| (ax + x, ay + y));
        (sx / n as f64, sy / n as f64)
    }
}

fn point_segment_dist_sq(px: f64, py: f64, x1: f64, y1: f64, x2: f64, y2: f64) -> f64 {
    let dx = x2 - x1;
    let dy = y2 - y1;
    let len_sq = dx * dx + dy * dy;
    if len_sq <= 1e-18 {
        return (px - x1).powi(2) + (py - y1).powi(2);
    }
    let t = (((px - x1) * dx + (py - y1) * dy) / len_sq).clamp(0.0, 1.0);
    let proj_x = x1 + t * dx;
    let proj_y = y1 + t * dy;
    (px - proj_x).powi(2) + (py - proj_y).powi(2)
}

#[derive(Serialize, Deserialize, Clone, Debug, Default)]
struct NavGraph {
    polygons: Vec<Polygon>,
    connections: Vec<Vec<usize>>,
}

impl NavGraph {
    fn add_node(&mut self, poly: Polygon) -> usize {
        let id = self.polygons.len();
        self.polygons.push(poly);
        self.connections.push(Vec::new());
        id
    }

    fn add_polygon_from_vertices(&mut self, vertices: Vec<(f64, f64)>) -> usize {
        self.add_node(Polygon::from_vertices(vertices))
    }

    fn add_rectangle(&mut self, min_x: f64, min_y: f64, w: f64, h: f64) -> usize {
        self.add_polygon_from_vertices(vec![
            (min_x, min_y),
            (min_x + w, min_y),
            (min_x + w, min_y + h),
            (min_x, min_y + h),
        ])
    }

    /// Add a one-way (directed) edge `from -> to`.
    fn add_directed_edge(&mut self, from: usize, to: usize) {
        if !self.connections[from].contains(&to) {
            self.connections[from].push(to);
        }
    }

    /// Add a bidirectional (undirected) edge `u <-> v`.
    fn add_edge(&mut self, u: usize, v: usize) {
        self.add_directed_edge(u, v);
        self.add_directed_edge(v, u);
    }

    fn bounds(&self) -> Option<((f64, f64), (f64, f64))> {
        let mut min_x = f64::INFINITY;
        let mut min_y = f64::INFINITY;
        let mut max_x = f64::NEG_INFINITY;
        let mut max_y = f64::NEG_INFINITY;
        let mut any = false;
        for p in &self.polygons {
            if let Some(((px0, py0), (px1, py1))) = p.bounds() {
                min_x = min_x.min(px0);
                min_y = min_y.min(py0);
                max_x = max_x.max(px1);
                max_y = max_y.max(py1);
                any = true;
            }
        }
        if any {
            Some(((min_x, min_y), (max_x, max_y)))
        } else {
            None
        }
    }

    fn contains_point(&self, x: f64, y: f64) -> bool {
        self.polygons.iter().any(|p| p.contains_point(x, y))
    }
}

// ---------------------------------------------------------------------------
// Scenario Config Schema (YAML)
// ---------------------------------------------------------------------------

#[derive(Serialize, Deserialize, Clone, Debug)]
struct AgentSpec {
    start_node: usize,
    goal_node: usize,
}

#[derive(Serialize, Deserialize, Clone, Debug)]
struct ScenarioConfig {
    name: String,
    description: String,
    nav_graph: NavGraph,
    agents: Vec<AgentSpec>,
    robot_radius: f64,
    robot_speed: f64,
    robot_spin_deg_per_sec: f64,
    free_space_cell_size: f64,
    max_cbs_nodes: usize,
    negotiate_queue_limit: Option<usize>,
    #[serde(default = "default_focal_weight")]
    cbs_focal_weight: f64,
}

fn default_focal_weight() -> f64 {
    1.0
}

// ---------------------------------------------------------------------------
// Adapters: NavGraph -> SimpleGraph & NavGraph -> Free-Space Occupancy Scenario
// ---------------------------------------------------------------------------

/// Convert a `NavGraph` into a `mapf::graph::SimpleGraph<Point, ()>`.
fn nav_graph_to_simple_graph(nav: &NavGraph) -> SimpleGraph<Point, ()> {
    let vertices: Vec<Point> = nav
        .polygons
        .iter()
        .map(|p| Point::new(p.centroid.0, p.centroid.1))
        .collect();

    let edges: Vec<Vec<(usize, ())>> = nav
        .connections
        .iter()
        .map(|neighbors| neighbors.iter().map(|&v| (v, ())).collect())
        .collect();

    SimpleGraph::new(vertices, edges)
}

/// Rasterize the continuous free space of a `NavGraph` (the union of all its polygons)
/// into a `mapf::negotiation::Scenario` occupancy grid for free-space CCBS.
fn nav_graph_to_free_space_scenario(cfg: &ScenarioConfig) -> RmfScenario {
    let nav = &cfg.nav_graph;
    let cs = cfg.free_space_cell_size;
    let ((min_x, min_y), (max_x, max_y)) = nav.bounds().expect("NavGraph must be non-empty");

    // Add a 2-cell obstacle border around the bounding box so free-space search stays bounded.
    let pad = 2i64;
    let min_gx = (min_x / cs).floor() as i64 - pad;
    let max_gx = (max_x / cs).ceil() as i64 + pad;
    let min_gy = (min_y / cs).floor() as i64 - pad;
    let max_gy = (max_y / cs).ceil() as i64 + pad;

    let mut occupancy: HashMap<i64, Vec<i64>> = HashMap::new();
    for gy in min_gy..=max_gy {
        let mut occupied_xs = Vec::new();
        for gx in min_gx..=max_gx {
            let center = Cell::new(gx, gy).center_point(cs);
            if !nav.contains_point(center.x, center.y) {
                occupied_xs.push(gx);
            }
        }
        if !occupied_xs.is_empty() {
            occupancy.insert(gy, occupied_xs);
        }
    }

    let mut agents = BTreeMap::new();
    for (i, spec) in cfg.agents.iter().enumerate() {
        let s = nav.polygons[spec.start_node].centroid;
        let g = nav.polygons[spec.goal_node].centroid;
        let sc = Cell::from_point(Point::new(s.0, s.1), cs);
        let gc = Cell::from_point(Point::new(g.0, g.1), cs);
        agents.insert(
            format!("agent_{i:02}"),
            RmfAgent {
                start: [sc.x, sc.y],
                yaw: 0.0,
                goal: [gc.x, gc.y],
                radius: cfg.robot_radius,
                speed: cfg.robot_speed,
                spin: cfg.robot_spin_deg_per_sec.to_radians(),
            },
        );
    }

    RmfScenario {
        agents,
        obstacles: vec![],
        occupancy,
        cell_size: cs,
        camera_bounds: None,
    }
}

// ---------------------------------------------------------------------------
// CCBS Solver over NavGraph (SimpleGraph<Point, ()> + SippSE2)
// ---------------------------------------------------------------------------

#[derive(Clone)]
struct Proposal {
    meta: NavMetaTrajectory,
    cost: Cost<f64>,
}

#[derive(Clone)]
struct Conflict {
    agent_a: usize,
    range_a: DecisionRange<StateSippSE2<usize>>,
    agent_b: usize,
    range_b: DecisionRange<StateSippSE2<usize>>,
    time: TimePoint,
}

fn find_spillover_conflict(
    iter_a: TrajectoryIter<WaypointSE2>,
    profile_a: &CircularProfile,
    wp_b: WaypointSE2,
    profile_b: &CircularProfile,
    trailing: bool,
) -> Option<(usize, TimePoint)> {
    let bb_b = BoundingBox::for_point(wp_b.point()).inflated_by(profile_b.footprint_radius());
    let wp_b: WaypointR2 = wp_b.into();
    let conflict_dist_sq = profile_a.conflict_distance_squared_for(profile_b);

    for (i_a, [wp0_a, wp1_a]) in iter_a.pairs().enumerate() {
        let wp0_a: WaypointR2 = wp0_a.into();
        let wp1_a: WaypointR2 = wp1_a.into();

        if trailing {
            if wp1_a.time < wp_b.time {
                continue;
            }
        } else if wp_b.time < wp0_a.time {
            break;
        }

        let (wp0_b, wp1_b) = if trailing {
            (wp_b, wp_b.with_time(wp1_a.time))
        } else {
            (wp_b.with_time(wp0_a.time), wp_b)
        };

        let t = if trailing { wp1_a.time } else { wp0_a.time };
        if have_conflict(
            (&wp0_a, &wp1_a),
            None,
            profile_a,
            (&wp0_b, &wp1_b),
            Some(bb_b),
            profile_b,
            conflict_dist_sq,
        ) {
            return Some((i_a, t));
        }
    }

    None
}

fn find_pair_conflict(
    mt_a: &NavMetaTrajectory,
    profile_a: &CircularProfile,
    mt_b: &NavMetaTrajectory,
    profile_b: &CircularProfile,
) -> Option<(
    DecisionRange<StateSippSE2<usize>>,
    DecisionRange<StateSippSE2<usize>>,
)> {
    let conflict_dist_sq = profile_a.conflict_distance_squared_for(profile_b);
    let mut iter_a = mt_a.trajectory.iter().pairs().enumerate();
    let mut iter_b = mt_b.trajectory.iter().pairs().enumerate();
    let mut next_a = iter_a.next();
    let mut next_b = iter_b.next();
    let mut bb_a = None;
    let mut bb_b = None;

    while let (Some((i_a, [wp0_a, wp1_a])), Some((i_b, [wp0_b, wp1_b]))) = (next_a, next_b) {
        if wp1_a.time <= wp0_b.time {
            bb_a = None;
            next_a = iter_a.next();
            continue;
        }
        if wp1_b.time <= wp0_a.time {
            bb_b = None;
            next_b = iter_b.next();
            continue;
        }

        let wp0_a: WaypointR2 = wp0_a.into();
        let wp1_a: WaypointR2 = wp1_a.into();
        let wp0_b: WaypointR2 = wp0_b.into();
        let wp1_b: WaypointR2 = wp1_b.into();

        if bb_a.is_none() {
            bb_a = Some(BoundingBox::for_line(profile_a, &wp0_a, &wp1_a));
        }
        if bb_b.is_none() {
            bb_b = Some(BoundingBox::for_line(profile_b, &wp0_b, &wp1_b));
        }

        if have_conflict(
            (&wp0_a, &wp1_a),
            bb_a,
            profile_a,
            (&wp0_b, &wp1_b),
            bb_b,
            profile_b,
            conflict_dist_sq,
        ) {
            return Some((mt_a.get_decision_range(i_a), mt_b.get_decision_range(i_b)));
        }

        if wp1_a.time < wp1_b.time {
            bb_a = None;
            next_a = iter_a.next();
        } else {
            bb_b = None;
            next_b = iter_b.next();
        }
    }

    if mt_b.trajectory.finish_motion_time() < mt_a.trajectory.finish_motion_time() {
        let wp_b = *mt_b.trajectory.finish_motion();
        if let Some((i_a, tf)) =
            find_spillover_conflict(mt_a.trajectory.iter(), profile_a, wp_b, profile_b, true)
        {
            return Some((
                mt_a.get_decision_range(i_a),
                DecisionRange::After(mt_b.final_state, tf),
            ));
        }
    } else if mt_a.trajectory.finish_motion_time() < mt_b.trajectory.finish_motion_time() {
        let wp_a = *mt_a.trajectory.finish_motion();
        if let Some((i_b, tf)) =
            find_spillover_conflict(mt_b.trajectory.iter(), profile_b, wp_a, profile_a, true)
        {
            return Some((
                DecisionRange::After(mt_a.final_state, tf),
                mt_b.get_decision_range(i_b),
            ));
        }
    }

    None
}

fn find_earliest_conflict(
    proposals: &HashMap<usize, Proposal>,
    profiles: &[CircularProfile],
) -> Option<Conflict> {
    let mut earliest: Option<Conflict> = None;
    let n = profiles.len();
    for a in 0..n {
        for b in (a + 1)..n {
            if let Some((range_a, range_b)) = find_pair_conflict(
                &proposals[&a].meta,
                &profiles[a],
                &proposals[&b].meta,
                &profiles[b],
            ) {
                let t = range_a
                    .initial_state()
                    .time()
                    .min(range_b.initial_state().time());
                let replace = earliest.as_ref().map_or(true, |c| t < c.time);
                if replace {
                    earliest = Some(Conflict {
                        agent_a: a,
                        range_a,
                        agent_b: b,
                        range_b,
                        time: t,
                    });
                }
            }
        }
    }
    earliest
}

struct CbsNode {
    cost: f64,
    num_conflicts: usize,
    proposals: HashMap<usize, Proposal>,
    environment: CcbsEnvironment<WaypointSE2, usize>,
}

fn count_all_conflicts(
    proposals: &HashMap<usize, Proposal>,
    profiles: &[CircularProfile],
) -> usize {
    let mut count = 0;
    let n = profiles.len();
    for a in 0..n {
        for b in (a + 1)..n {
            if find_pair_conflict(
                &proposals[&a].meta,
                &profiles[a],
                &proposals[&b].meta,
                &profiles[b],
            )
            .is_some()
            {
                count += 1;
            }
        }
    }
    count
}

struct CcbsResult {
    nodes_expanded: usize,
    makespan_s: f64,
    sum_of_costs_s: f64,
    total_path_length: f64,
}

fn solve_ccbs_on_nav_graph(cfg: &ScenarioConfig) -> Option<CcbsResult> {
    let graph = SharedGraph::new(nav_graph_to_simple_graph(&cfg.nav_graph));
    let n_agents = cfg.agents.len();
    let profile = CircularProfile::new(cfg.robot_radius, 0.0, 0.0).ok()?;
    let profiles = vec![profile; n_agents];
    let spin = cfg.robot_spin_deg_per_sec.to_radians();

    let planners: Vec<_> = (0..n_agents)
        .map(|_| {
            let env = Arc::new(CcbsEnvironment::new(Arc::new(DynamicEnvironment::new(
                profile,
            ))));
            let extrapolator = DifferentialDriveLineFollow::new(cfg.robot_speed, spin).unwrap();
            let weight = TravelEffortCost::default();
            Planner::new(AStarConnect(
                SippSE2::new_sipp_se2(graph.clone(), graph.clone(), extrapolator, env, weight)
                    .unwrap(),
            ))
            .with_halting(QueueLengthLimit(Some(20_000)))
        })
        .collect();

    let starts: Vec<StartSE2<usize>> = cfg
        .agents
        .iter()
        .map(|a| StartSE2 {
            time: TimePoint::zero(),
            key: a.start_node,
            orientation: Orientation::from_angle(0.0),
        })
        .collect();
    let goals: Vec<GoalSE2<usize>> = cfg
        .agents
        .iter()
        .map(|a| GoalSE2::new(a.goal_node))
        .collect();

    let mut root_proposals = HashMap::new();
    let mut root_cost = 0.0;
    for i in 0..n_agents {
        let sol = planners[i]
            .plan(starts[i], goals[i])
            .ok()?
            .solve()
            .ok()?
            .solution()?;
        let mt = sol
            .make_trajectory_or_hold(Duration::from_secs(1))
            .ok()?
            .with_indefinite_finish_time(true);
        root_cost += sol.total_cost.0;
        root_proposals.insert(
            i,
            Proposal {
                meta: mt,
                cost: sol.total_cost,
            },
        );
    }

    let base_env = Arc::new(DynamicEnvironment::new(
        CircularProfile::new(0.0, 0.0, 0.0).unwrap(),
    ));
    let root_conflicts = count_all_conflicts(&root_proposals, &profiles);
    let mut open: Vec<CbsNode> = vec![CbsNode {
        cost: root_cost,
        num_conflicts: root_conflicts,
        proposals: root_proposals,
        environment: CcbsEnvironment::new(base_env),
    }];

    let focal_weight = cfg.cbs_focal_weight.max(1.0);
    let mut nodes_expanded = 0;
    while !open.is_empty() {
        // Focal selection: pick minimum-conflict node within `focal_weight * min_cost`.
        let min_cost = open.iter().map(|n| n.cost).fold(f64::INFINITY, f64::min);
        let threshold = min_cost * focal_weight;
        let best_idx = open
            .iter()
            .enumerate()
            .filter(|(_, n)| n.cost <= threshold + 1e-9)
            .min_by(|(_, a), (_, b)| {
                a.num_conflicts
                    .cmp(&b.num_conflicts)
                    .then_with(|| a.cost.partial_cmp(&b.cost).unwrap_or(Ordering::Equal))
            })
            .map(|(idx, _)| idx)
            .unwrap_or(0);
        let node = open.swap_remove(best_idx);

        nodes_expanded += 1;
        if nodes_expanded > cfg.max_cbs_nodes {
            return None;
        }

        let Some(conflict) = find_earliest_conflict(&node.proposals, &profiles) else {
            let trajectories: Vec<&NavMetaTrajectory> =
                (0..n_agents).map(|i| &node.proposals[&i].meta).collect();
            let makespan_s = trajectories
                .iter()
                .map(|mt| mt.trajectory.finish_motion_time().as_secs_f64())
                .fold(0.0_f64, f64::max);
            let sum_of_costs_s: f64 = trajectories
                .iter()
                .map(|mt| mt.trajectory.finish_motion_time().as_secs_f64())
                .sum();
            let total_path_length: f64 = trajectories
                .iter()
                .map(|mt| {
                    mt.trajectory
                        .iter()
                        .pairs()
                        .map(|[a, b]| (b.point() - a.point()).norm())
                        .sum::<f64>()
                })
                .sum();
            return Some(CcbsResult {
                nodes_expanded,
                makespan_s,
                sum_of_costs_s,
                total_path_length,
            });
        };

        let finish_time = node
            .proposals
            .values()
            .map(|p| p.meta.trajectory.finish_motion_time())
            .max()
            .unwrap_or_else(TimePoint::zero);

        for (concede_agent, concede_range, other_agent, other_range) in [
            (
                conflict.agent_a,
                conflict.range_a,
                conflict.agent_b,
                conflict.range_b,
            ),
            (
                conflict.agent_b,
                conflict.range_b,
                conflict.agent_a,
                conflict.range_a,
            ),
        ] {
            let mut env = node.environment.clone();
            let env_constraint = CcbsConstraint {
                obstacle: DynamicCircularObstacle::new(profiles[other_agent]).with_trajectory(
                    Some(
                        node.proposals[&other_agent]
                            .meta
                            .get_trajectory_segment(&other_range),
                    ),
                ),
                mask: other_agent,
            };

            match concede_range {
                DecisionRange::Before(s, _) | DecisionRange::After(s, _) => {
                    env.insert_constraint((s.key.vertex, s.key.vertex), env_constraint);
                }
                DecisionRange::Between(range) => {
                    env.insert_constraint(
                        (range[0].state.key.vertex, range[1].state.key.vertex),
                        env_constraint,
                    );
                }
            }

            env.overlay_profile(profiles[concede_agent]);
            env.set_mask(Some(concede_agent));

            let Ok(mut search) = planners[concede_agent]
                .clone()
                .configure(|cfg| cfg.modify_environment(|_| Ok(env.clone())))
                .unwrap()
                .plan(
                    starts[concede_agent],
                    goals[concede_agent].with_minimum_time(Some(finish_time)),
                )
            else {
                continue;
            };

            let Ok(SearchStatus::Solved(sol)) = search.solve() else {
                continue;
            };

            let Ok(mt) = sol.make_trajectory_or_hold::<WaypointSE2>(Duration::from_secs(1)) else {
                continue;
            };
            let mt = mt.with_indefinite_finish_time(true);

            let mut next_proposals = node.proposals.clone();
            next_proposals.insert(
                concede_agent,
                Proposal {
                    meta: mt,
                    cost: sol.total_cost,
                },
            );
            let next_cost: f64 = next_proposals.values().map(|p| p.cost.0).sum();
            let next_conflicts = count_all_conflicts(&next_proposals, &profiles);

            open.push(CbsNode {
                cost: next_cost,
                num_conflicts: next_conflicts,
                proposals: next_proposals,
                environment: env,
            });
        }
    }

    None
}

// ---------------------------------------------------------------------------
// Scenario Generators
// ---------------------------------------------------------------------------

fn rotate_point(p: (f64, f64), angle_rad: f64) -> (f64, f64) {
    let (s, c) = angle_rad.sin_cos();
    (p.0 * c - p.1 * s, p.0 * s + p.1 * c)
}

fn add_rotated_rect(
    nav: &mut NavGraph,
    min_x: f64,
    min_y: f64,
    w: f64,
    h: f64,
    angle_rad: f64,
) -> usize {
    let verts = vec![
        rotate_point((min_x, min_y), angle_rad),
        rotate_point((min_x + w, min_y), angle_rad),
        rotate_point((min_x + w, min_y + h), angle_rad),
        rotate_point((min_x, min_y + h), angle_rad),
    ];
    nav.add_node(Polygon::from_vertices(verts))
}

/// 1. 45-degree rotated 2-lane X-junction (28 polygons, 8 agents).
/// Stresses grid rasterization (staircased 45-deg walls) and 8-way central crossing.
fn build_angled_x_junction() -> ScenarioConfig {
    let mut nav = NavGraph::default();
    let s = 1.8_f64; // lane width & segment length (meters)
    let angle = std::f64::consts::FRAC_PI_4; // 45 degrees

    // Grid coordinates (ix, iy) forming a 2-lane cross:
    // Center 2x2: ix in 0..=1, iy in 0..=1
    // 4 arms of length 3: ix in -3..=-1 or 2..=4 (with iy in 0..=1),
    //                     iy in -3..=-1 or 2..=4 (with ix in 0..=1).
    let mut coords = Vec::new();
    for ix in -3..=4 {
        for iy in -3..=4 {
            if (0..=1).contains(&ix) || (0..=1).contains(&iy) {
                coords.push((ix, iy));
            }
        }
    }

    let mut coord_to_id: HashMap<(i32, i32), usize> = HashMap::new();
    for &(ix, iy) in &coords {
        let id = add_rotated_rect(&mut nav, ix as f64 * s, iy as f64 * s, s, s, angle);
        coord_to_id.insert((ix, iy), id);
    }

    for &(ix, iy) in &coords {
        let u = coord_to_id[&(ix, iy)];
        if let Some(&v) = coord_to_id.get(&(ix + 1, iy)) {
            nav.add_edge(u, v);
        }
        if let Some(&v) = coord_to_id.get(&(ix, iy + 1)) {
            nav.add_edge(u, v);
        }
    }

    let id = |ix: i32, iy: i32| coord_to_id[&(ix, iy)];
    let agents = vec![
        // West arm -> East arm
        AgentSpec {
            start_node: id(-3, 0),
            goal_node: id(4, 1),
        },
        AgentSpec {
            start_node: id(-3, 1),
            goal_node: id(4, 0),
        },
        // East arm -> West arm
        AgentSpec {
            start_node: id(4, 0),
            goal_node: id(-3, 1),
        },
        AgentSpec {
            start_node: id(4, 1),
            goal_node: id(-3, 0),
        },
        // South arm -> North arm
        AgentSpec {
            start_node: id(0, -3),
            goal_node: id(1, 4),
        },
        AgentSpec {
            start_node: id(1, -3),
            goal_node: id(0, 4),
        },
        // North arm -> South arm
        AgentSpec {
            start_node: id(0, 4),
            goal_node: id(1, -3),
        },
        AgentSpec {
            start_node: id(1, 4),
            goal_node: id(0, -3),
        },
    ];

    ScenarioConfig {
        name: "angled_x_junction".into(),
        description: "45-deg rotated 2-lane X-junction (28 polygons, 8 agents swapping diagonally)"
            .into(),
        nav_graph: nav,
        agents,
        robot_radius: 0.45,
        robot_speed: 1.0,
        robot_spin_deg_per_sec: 180.0,
        free_space_cell_size: 0.5,
        max_cbs_nodes: 500,
        negotiate_queue_limit: Some(5000),
        cbs_focal_weight: 1.2,
    }
}

/// 2. Hop-Count Trap: short 12m corridor (many small polygons) vs. long 36m detour (3 giant polygons).
/// Tests metric-aware routing across non-uniform polygon sizes.
fn build_hop_count_trap() -> ScenarioConfig {
    let mut nav = NavGraph::default();

    // West 2x2 staging area: x in [0, 4], y in [0, 4]
    let w00 = nav.add_rectangle(0.0, 0.0, 2.0, 2.0);
    let w01 = nav.add_rectangle(0.0, 2.0, 2.0, 2.0);
    let w10 = nav.add_rectangle(2.0, 0.0, 2.0, 2.0);
    let w11 = nav.add_rectangle(2.0, 2.0, 2.0, 2.0);
    nav.add_edge(w00, w01);
    nav.add_edge(w10, w11);
    nav.add_edge(w00, w10);
    nav.add_edge(w01, w11);

    // Lower straight corridor: 6 columns x 2 lanes of 2.0x2.0 polygons (x in [4, 16], y in [0, 4])
    let mut low = vec![[0usize; 2]; 6];
    for col in 0..6 {
        let x = 4.0 + col as f64 * 2.0;
        low[col][0] = nav.add_rectangle(x, 0.0, 2.0, 2.0);
        low[col][1] = nav.add_rectangle(x, 2.0, 2.0, 2.0);
        nav.add_edge(low[col][0], low[col][1]);
        if col > 0 {
            nav.add_edge(low[col - 1][0], low[col][0]);
            nav.add_edge(low[col - 1][1], low[col][1]);
        }
    }
    nav.add_edge(w10, low[0][0]);
    nav.add_edge(w11, low[0][1]);

    // East 2x2 staging area: x in [16, 20], y in [0, 4]
    let e00 = nav.add_rectangle(16.0, 0.0, 2.0, 2.0);
    let e01 = nav.add_rectangle(16.0, 2.0, 2.0, 2.0);
    let e10 = nav.add_rectangle(18.0, 0.0, 2.0, 2.0);
    let e11 = nav.add_rectangle(18.0, 2.0, 2.0, 2.0);
    nav.add_edge(e00, e01);
    nav.add_edge(e10, e11);
    nav.add_edge(e00, e10);
    nav.add_edge(e01, e11);
    nav.add_edge(low[5][0], e00);
    nav.add_edge(low[5][1], e01);

    // Upper "Hop-Count Trap" detour: only 3 huge polygons (~36m long, 4 hops vs 7 hops)
    let u_left = nav.add_rectangle(2.0, 4.0, 2.0, 10.0);
    let u_top = nav.add_rectangle(2.0, 14.0, 16.0, 2.0);
    let u_right = nav.add_rectangle(16.0, 4.0, 2.0, 10.0);
    nav.add_edge(w11, u_left);
    nav.add_edge(u_left, u_top);
    nav.add_edge(u_top, u_right);
    nav.add_edge(u_right, e01);

    let agents = vec![
        AgentSpec {
            start_node: w00,
            goal_node: e11,
        },
        AgentSpec {
            start_node: w01,
            goal_node: e10,
        },
        AgentSpec {
            start_node: w10,
            goal_node: e01,
        },
        AgentSpec {
            start_node: w11,
            goal_node: e00,
        },
        AgentSpec {
            start_node: e00,
            goal_node: w11,
        },
        AgentSpec {
            start_node: e01,
            goal_node: w10,
        },
        AgentSpec {
            start_node: e10,
            goal_node: w01,
        },
        AgentSpec {
            start_node: e11,
            goal_node: w00,
        },
    ];

    ScenarioConfig {
        name: "hop_count_trap".into(),
        description: "8-agent East-West swap: 7-hop 12m corridor vs 4-hop 36m giant-polygon loop"
            .into(),
        nav_graph: nav,
        agents,
        robot_radius: 0.45,
        robot_speed: 1.0,
        robot_spin_deg_per_sec: 180.0,
        free_space_cell_size: 1.0,
        max_cbs_nodes: 500,
        negotiate_queue_limit: Some(5000),
        cbs_focal_weight: 1.2,
    }
}

/// 3. Scaled 3x11 Highway with 12 Drop-off Bays (45 polygons, 12 agents).
/// Heavy opposing bay-swap congestion that taxes CBS branching.
fn build_highway_12_agents() -> ScenarioConfig {
    let mut nav = NavGraph::default();
    let grid_size = 2.0_f64;
    let width = 3;
    let height = 11;
    let lane_widths = [1.3 * grid_size, grid_size, 1.3 * grid_size];
    let lane_x = [0.0, lane_widths[0], lane_widths[0] + lane_widths[1]];
    let total_w: f64 = lane_widths.iter().sum();

    for i in 0..width {
        for j in 0..height {
            nav.add_rectangle(lane_x[i], j as f64 * grid_size, lane_widths[i], grid_size);
        }
    }
    let node_id = |i: usize, j: usize| i * height + j;
    for i in 0..width {
        for j in 0..height {
            let u = node_id(i, j);
            if i + 1 < width {
                nav.add_edge(u, node_id(i + 1, j));
            }
            if j + 1 < height {
                nav.add_edge(u, node_id(i, j + 1));
            }
        }
    }

    let bay_rows = [0usize, 2, 4, 6, 8, 10];
    let bay_w = 1.5 * grid_size;
    let bay_h = 1.0 * grid_size;
    let mut left_bays = Vec::new();
    let mut right_bays = Vec::new();
    for &j in &bay_rows {
        let y = j as f64 * grid_size;
        let lb = nav.add_rectangle(-bay_w, y, bay_w, bay_h);
        nav.add_edge(lb, node_id(0, j));
        left_bays.push(lb);

        let rb = nav.add_rectangle(total_w, y, bay_w, bay_h);
        nav.add_edge(rb, node_id(2, j));
        right_bays.push(rb);
    }

    let mut agents = Vec::new();
    let m = bay_rows.len();
    for k in 0..m {
        agents.push(AgentSpec {
            start_node: left_bays[k],
            goal_node: right_bays[m - 1 - k],
        });
    }
    for k in 0..m {
        agents.push(AgentSpec {
            start_node: right_bays[k],
            goal_node: left_bays[m - 1 - k],
        });
    }

    ScenarioConfig {
        name: "highway_12_agents".into(),
        description: "3x11 variable-width highway with 12 drop-off bays (45 polygons, 12 agents)"
            .into(),
        nav_graph: nav,
        agents,
        robot_radius: 0.45,
        robot_speed: 1.0,
        robot_spin_deg_per_sec: 180.0,
        free_space_cell_size: 1.0,
        max_cbs_nodes: 500,
        negotiate_queue_limit: Some(5000),
        cbs_focal_weight: 1.2,
    }
}

/// 4. Irregular Multi-Room Building with Triangular Atrium & Service Loop (19 polygons, 8 agents).
/// Highlights 1-robot-per-big-hall mutex (NavGraph) vs multi-robot room sharing (Free-Space CCBS).
fn build_multi_room_loop() -> ScenarioConfig {
    let mut nav = NavGraph::default();

    // Central Large Hall: [6, 14] x [4, 10] (8m x 6m)
    let hall = nav.add_rectangle(6.0, 4.0, 8.0, 6.0);

    // West Corridor & 2 West Rooms
    let w_corr = nav.add_rectangle(4.0, 6.0, 2.0, 2.0);
    let w_north = nav.add_rectangle(0.0, 7.0, 4.0, 3.0);
    let w_south = nav.add_rectangle(0.0, 4.0, 4.0, 3.0);
    nav.add_edge(hall, w_corr);
    nav.add_edge(w_corr, w_north);
    nav.add_edge(w_corr, w_south);
    nav.add_edge(w_north, w_south);

    // East Corridor & 2 East Rooms
    let e_corr = nav.add_rectangle(14.0, 6.0, 2.0, 2.0);
    let e_north = nav.add_rectangle(16.0, 7.0, 4.0, 3.0);
    let e_south = nav.add_rectangle(16.0, 4.0, 4.0, 3.0);
    nav.add_edge(hall, e_corr);
    nav.add_edge(e_corr, e_north);
    nav.add_edge(e_corr, e_south);
    nav.add_edge(e_north, e_south);

    // North Corridor & 2 North Offices
    let n_corr = nav.add_rectangle(9.0, 10.0, 2.0, 2.0);
    let n_west = nav.add_rectangle(6.0, 12.0, 4.0, 3.0);
    let n_east = nav.add_rectangle(10.0, 12.0, 4.0, 3.0);
    nav.add_edge(hall, n_corr);
    nav.add_edge(n_corr, n_west);
    nav.add_edge(n_corr, n_east);
    nav.add_edge(n_west, n_east);

    // Service loop connecting West <-> North <-> East around the Central Hall
    let nw_loop1 = nav.add_rectangle(0.0, 10.0, 2.0, 4.0);
    let nw_loop2 = nav.add_rectangle(2.0, 12.0, 4.0, 2.0);
    nav.add_edge(w_north, nw_loop1);
    nav.add_edge(nw_loop1, nw_loop2);
    nav.add_edge(nw_loop2, n_west);

    let ne_loop1 = nav.add_rectangle(18.0, 10.0, 2.0, 4.0);
    let ne_loop2 = nav.add_rectangle(14.0, 12.0, 4.0, 2.0);
    nav.add_edge(e_north, ne_loop1);
    nav.add_edge(ne_loop1, ne_loop2);
    nav.add_edge(ne_loop2, n_east);

    // South Triangular Atrium (split into 2 adjacent triangles/bays) + South Loop
    let s_tri_w = nav.add_polygon_from_vertices(vec![(6.0, 4.0), (10.0, 4.0), (10.0, 0.0)]);
    let s_tri_e = nav.add_polygon_from_vertices(vec![(10.0, 4.0), (14.0, 4.0), (10.0, 0.0)]);
    nav.add_edge(hall, s_tri_w);
    nav.add_edge(hall, s_tri_e);
    nav.add_edge(s_tri_w, s_tri_e);

    // South-West and South-East return corridors (creates lower loops too)
    let sw_corr = nav.add_rectangle(2.0, 2.0, 6.0, 2.0);
    let se_corr = nav.add_rectangle(12.0, 2.0, 6.0, 2.0);
    nav.add_edge(w_south, sw_corr);
    nav.add_edge(sw_corr, s_tri_w);
    nav.add_edge(e_south, se_corr);
    nav.add_edge(se_corr, s_tri_e);

    let agents = vec![
        AgentSpec {
            start_node: w_north,
            goal_node: e_south,
        },
        AgentSpec {
            start_node: w_south,
            goal_node: e_north,
        },
        AgentSpec {
            start_node: e_north,
            goal_node: w_south,
        },
        AgentSpec {
            start_node: e_south,
            goal_node: w_north,
        },
        AgentSpec {
            start_node: n_west,
            goal_node: s_tri_e,
        },
        AgentSpec {
            start_node: n_east,
            goal_node: s_tri_w,
        },
        AgentSpec {
            start_node: s_tri_w,
            goal_node: n_east,
        },
        AgentSpec {
            start_node: s_tri_e,
            goal_node: n_west,
        },
    ];

    ScenarioConfig {
        name: "multi_room_loop".into(),
        description: "Irregular multi-room building with 8x6m central hall, triangular atrium, and service loops (19 polygons, 8 agents)".into(),
        nav_graph: nav,
        agents,
        robot_radius: 0.45,
        robot_speed: 1.0,
        robot_spin_deg_per_sec: 180.0,
        free_space_cell_size: 1.0,
        max_cbs_nodes: 500,
        negotiate_queue_limit: Some(5000),
        cbs_focal_weight: 1.2,
    }
}

/// 5. One-Way Divided Highway Loop with Bays (18 polygons, 6 agents).
/// Demonstrates directed edges in `SimpleGraph` / `SippSE2`: the south lane is strictly
/// eastbound, the north lane is strictly westbound, and the ends are one-way turnarounds.
/// Agents whose goal lies "upstream" on the same lane must loop around rather than travel
/// against traffic. (Note: Free-Space CCBS uses an undirected occupancy grid and ignores
/// lane directionality.)
fn build_one_way_loop() -> ScenarioConfig {
    let mut nav = NavGraph::default();
    let s = 2.0_f64;
    let cols = 6usize;

    // Two parallel lanes:
    //   south[col] (y in [0, 2]): strictly eastbound (col -> col + 1)
    //   north[col] (y in [2, 4]): strictly westbound (col -> col - 1)
    let mut south = Vec::with_capacity(cols);
    let mut north = Vec::with_capacity(cols);
    for col in 0..cols {
        let x = col as f64 * s;
        south.push(nav.add_rectangle(x, 0.0, s, s));
        north.push(nav.add_rectangle(x, s, s, s));
    }

    for col in 0..(cols - 1) {
        nav.add_directed_edge(south[col], south[col + 1]); // eastbound
        nav.add_directed_edge(north[col + 1], north[col]); // westbound
    }
    // Directed end turnarounds forming a counter-clockwise traffic loop
    nav.add_directed_edge(south[cols - 1], north[cols - 1]); // east turnaround (S -> N)
    nav.add_directed_edge(north[0], south[0]); // west turnaround (N -> S)

    // Bidirectional drop-off bays off the lanes and ends
    let w_bay = nav.add_rectangle(-s, 0.0, s, s);
    let e_bay = nav.add_rectangle(cols as f64 * s, s, s, s);
    let s_bay_1 = nav.add_rectangle(1.0 * s, -s, s, s);
    let s_bay_2 = nav.add_rectangle(4.0 * s, -s, s, s);
    let n_bay_1 = nav.add_rectangle(1.0 * s, 2.0 * s, s, s);
    let n_bay_2 = nav.add_rectangle(4.0 * s, 2.0 * s, s, s);

    nav.add_edge(w_bay, south[0]);
    nav.add_edge(e_bay, north[cols - 1]);
    nav.add_edge(s_bay_1, south[1]);
    nav.add_edge(s_bay_2, south[4]);
    nav.add_edge(n_bay_1, north[1]);
    nav.add_edge(n_bay_2, north[4]);

    let agents = vec![
        // Must loop east -> north -> west -> south to reach upstream bay s_bay_1
        AgentSpec {
            start_node: s_bay_2,
            goal_node: s_bay_1,
        },
        // Must loop west -> south -> east -> north to reach upstream bay n_bay_2
        AgentSpec {
            start_node: n_bay_1,
            goal_node: n_bay_2,
        },
        // Natural flow along the one-way lanes
        AgentSpec {
            start_node: w_bay,
            goal_node: e_bay,
        },
        AgentSpec {
            start_node: e_bay,
            goal_node: w_bay,
        },
        AgentSpec {
            start_node: s_bay_1,
            goal_node: n_bay_1,
        },
        AgentSpec {
            start_node: n_bay_2,
            goal_node: s_bay_2,
        },
    ];

    ScenarioConfig {
        name: "one_way_loop".into(),
        description:
            "One-way divided highway loop with directed lanes & turnarounds (18 polygons, 6 agents)"
                .into(),
        nav_graph: nav,
        agents,
        robot_radius: 0.45,
        robot_speed: 1.0,
        robot_spin_deg_per_sec: 180.0,
        free_space_cell_size: 1.0,
        max_cbs_nodes: 500,
        negotiate_queue_limit: Some(5000),
        cbs_focal_weight: 1.2,
    }
}

fn default_scenarios() -> Vec<ScenarioConfig> {
    vec![
        build_angled_x_junction(),
        build_hop_count_trap(),
        build_highway_12_agents(),
        build_multi_room_loop(),
        build_one_way_loop(),
    ]
}

fn generate_default_scenarios(dir: &Path) {
    fs::create_dir_all(dir).expect("failed to create scenarios dir");
    for sc in default_scenarios() {
        let path = dir.join(format!("{}.yaml", sc.name));
        let yaml = serde_yaml::to_string(&sc).expect("serialize scenario");
        fs::write(&path, yaml).expect("write scenario file");
        println!("Wrote {}", path.display());
    }
}

// ---------------------------------------------------------------------------
// Runner & Summary Table
// ---------------------------------------------------------------------------

struct Row {
    scenario: String,
    solver: String,
    status: String,
    time_ms: f64,
    makespan_s: String,
    soc_s: String,
    path_len_m: String,
    notes: String,
}

fn run_scenario(cfg: &ScenarioConfig) -> Vec<Row> {
    println!("\n======================================================================");
    println!(
        "Scenario: {} ({} polygons, {} agents)",
        cfg.name,
        cfg.nav_graph.polygons.len(),
        cfg.agents.len()
    );
    println!("  {}", cfg.description);
    println!("======================================================================");

    let mut rows = Vec::new();

    // 1. NavGraph CCBS (mapf SippSE2 on SimpleGraph)
    let t1 = Instant::now();
    let ccbs = solve_ccbs_on_nav_graph(cfg);
    let ccbs_ms = t1.elapsed().as_secs_f64() * 1e3;
    match ccbs {
        Some(res) => {
            println!(
                "  [NavGraph CCBS]      OK in {:.2} ms | cbs_nodes={} | makespan={:.2}s | soc={:.2}s | len={:.2}m",
                ccbs_ms, res.nodes_expanded, res.makespan_s, res.sum_of_costs_s, res.total_path_length
            );
            rows.push(Row {
                scenario: cfg.name.clone(),
                solver: "NavGraph CCBS".into(),
                status: "OK".into(),
                time_ms: ccbs_ms,
                makespan_s: format!("{:.2}", res.makespan_s),
                soc_s: format!("{:.2}", res.sum_of_costs_s),
                path_len_m: format!("{:.2}", res.total_path_length),
                notes: format!("nodes={}", res.nodes_expanded),
            });
        }
        None => {
            println!(
                "  [NavGraph CCBS]      FAIL/LIMIT in {:.2} ms (limit={} nodes)",
                ccbs_ms, cfg.max_cbs_nodes
            );
            rows.push(Row {
                scenario: cfg.name.clone(),
                solver: "NavGraph CCBS".into(),
                status: "LIMIT".into(),
                time_ms: ccbs_ms,
                makespan_s: "-".into(),
                soc_s: "-".into(),
                path_len_m: "-".into(),
                notes: format!(">{} nodes", cfg.max_cbs_nodes),
            });
        }
    }

    // 2. Free-Space CCBS via mapf::negotiation::negotiate
    let rmf_scen = nav_graph_to_free_space_scenario(cfg);
    let t2 = Instant::now();
    let neg_res = negotiate(&rmf_scen, cfg.negotiate_queue_limit);
    let neg_ms = t2.elapsed().as_secs_f64() * 1e3;

    match neg_res {
        Ok((sol_node, arena, _name_map)) => {
            let makespan_s = sol_node
                .proposals
                .values()
                .map(|p| p.meta.trajectory.finish_motion_time().as_secs_f64())
                .fold(0.0_f64, f64::max);
            let soc_s: f64 = sol_node
                .proposals
                .values()
                .map(|p| p.meta.trajectory.finish_motion_time().as_secs_f64())
                .sum();
            let path_len: f64 = sol_node
                .proposals
                .values()
                .map(|p| {
                    p.meta
                        .trajectory
                        .iter()
                        .pairs()
                        .map(|[a, b]| (b.point() - a.point()).norm())
                        .sum::<f64>()
                })
                .sum();
            println!(
                "  [Free-Space CCBS]    OK in {:.2} ms | arena={} | makespan={:.2}s | soc={:.2}s | len={:.2}m (cell={:.2}m)",
                neg_ms,
                arena.len(),
                makespan_s,
                soc_s,
                path_len,
                cfg.free_space_cell_size
            );
            rows.push(Row {
                scenario: cfg.name.clone(),
                solver: "Free-Space CCBS".into(),
                status: "OK".into(),
                time_ms: neg_ms,
                makespan_s: format!("{:.2}", makespan_s),
                soc_s: format!("{:.2}", soc_s),
                path_len_m: format!("{:.2}", path_len),
                notes: format!("cell={}m, arena={}", cfg.free_space_cell_size, arena.len()),
            });
        }
        Err(e) => {
            let err_short = match &e {
                mapf::negotiation::NegotiationError::ConflictingEndpoints(_) => {
                    "ConflictingEndpoints"
                }
                mapf::negotiation::NegotiationError::PlanningImpossible(_) => "PlanningImpossible",
                mapf::negotiation::NegotiationError::PlanningFailed(_) => "PlanningFailed",
            };
            println!(
                "  [Free-Space CCBS]    FAIL ({}) in {:.2} ms (cell={:.2}m)",
                err_short, neg_ms, cfg.free_space_cell_size
            );
            rows.push(Row {
                scenario: cfg.name.clone(),
                solver: "Free-Space CCBS".into(),
                status: "FAIL".into(),
                time_ms: neg_ms,
                makespan_s: "-".into(),
                soc_s: "-".into(),
                path_len_m: "-".into(),
                notes: format!("{} (cell={}m)", err_short, cfg.free_space_cell_size),
            });
        }
    }

    rows
}

fn main() {
    let args: Vec<String> = std::env::args().skip(1).collect();
    let default_dir = PathBuf::from("scenarios");

    if args.iter().any(|a| a == "--generate-scenarios") {
        generate_default_scenarios(&default_dir);
        return;
    }

    let scenarios: Vec<ScenarioConfig> = if args.is_empty() {
        default_scenarios()
    } else {
        args.into_iter()
            .map(PathBuf::from)
            .map(|path| {
                let data = fs::read_to_string(&path)
                    .unwrap_or_else(|e| panic!("Failed to read {}: {}", path.display(), e));
                serde_yaml::from_str(&data)
                    .unwrap_or_else(|e| panic!("Failed to parse {}: {}", path.display(), e))
            })
            .collect()
    };

    let mut all_rows = Vec::new();
    for cfg in &scenarios {
        all_rows.extend(run_scenario(cfg));
    }

    println!("\n========================== SUMMARY ==========================");
    println!(
        "{:<20} | {:<17} | {:<6} | {:>10} | {:>9} | {:>8} | {:>8} | {}",
        "Scenario", "Solver", "Status", "Time (ms)", "Makespan", "SOC (s)", "Len (m)", "Notes"
    );
    println!("{}", "-".repeat(110));
    for r in all_rows {
        println!(
            "{:<20} | {:<17} | {:<6} | {:>10.3} | {:>9} | {:>8} | {:>8} | {}",
            r.scenario, r.solver, r.status, r.time_ms, r.makespan_s, r.soc_s, r.path_len_m, r.notes
        );
    }
}
