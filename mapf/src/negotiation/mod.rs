/*
 * Copyright (C) 2023 Open Source Robotics Foundation
 *
 * Licensed under the Apache License, Version 2.0 (the "License");
 * you may not use this file except in compliance with the License.
 * You may obtain a copy of the License at
 *
 *     http://www.apache.org/licenses/LICENSE-2.0
 *
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an "AS IS" BASIS,
 * WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
 * See the License for the specific language governing permissions and
 * limitations under the License.
 *
 */

pub mod scenario;
pub use scenario::*;

use crate::{
    algorithm::{
        path::{DecisionRange, MetaTrajectory},
        AStarConnect, SearchStatus,
    },
    domain::{ClosedStatus, Configurable, Cost, Key, Reversible},
    error::{StdError, ThisError},
    graph::{occupancy::*, Graph, SharedGraph},
    motion::{
        have_conflict,
        r2::{Positioned, WaypointR2},
        se2::{DifferentialDriveLineFollow, GoalSE2, MaybeOriented, StartSE2, WaypointSE2},
        trajectory::TrajectoryIter,
        BoundingBox, CcbsConstraint, CcbsEnvironment, CircularProfile, Duration,
        DynamicCircularObstacle, DynamicEnvironment, SpeedLimiter, TimePoint, Timed,
        TravelEffortCost,
    },
    planner::{
        halt::{Cancellation, QueueLengthLimit},
        Planner,
    },
    premade::{SippSE2, StateSippSE2},
    util::triangular_for,
};
use std::{
    borrow::Borrow,
    cmp::Reverse,
    collections::{BTreeSet, HashMap, HashSet},
    fmt::Debug,
    hash::Hash,
    sync::Arc,
};

#[derive(Debug, ThisError)]
pub enum NegotiationError<K = Cell> {
    #[error("Some endpoints have a conflict:\n{0:?}")]
    ConflictingEndpoints(HashMap<String, String>),
    #[error("It was impossible to find a basic plan for {0}")]
    PlanningImpossible(String),
    #[error("A solution might have been possible, but we failed to find it")]
    PlanningFailed((Vec<NegotiationNode<K>>, HashMap<usize, String>)),
    #[error("Negotiation was cancelled")]
    Cancelled,
}

/// Specification of a single agent participating in a graph-based CCBS
/// negotiation.
#[derive(Clone)]
pub struct NegotiationAgent<G, H = G>
where
    G: Graph,
{
    pub name: String,
    pub activity_graph: SharedGraph<G>,
    pub heuristic_graph: SharedGraph<H>,
    pub start: StartSE2<G::Key>,
    pub goal: GoalSE2<G::Key>,
    pub profile: CircularProfile,
    pub extrapolator: DifferentialDriveLineFollow,
    pub weight: TravelEffortCost,
}

impl<G> NegotiationAgent<G, G>
where
    G: Graph,
{
    /// Construct an agent that uses the same graph for both activity expansion
    /// and heuristic calculation, with default [`TravelEffortCost`].
    pub fn new(
        name: impl Into<String>,
        graph: SharedGraph<G>,
        start: StartSE2<G::Key>,
        goal: GoalSE2<G::Key>,
        profile: CircularProfile,
        extrapolator: DifferentialDriveLineFollow,
    ) -> Self {
        Self {
            name: name.into(),
            activity_graph: graph.clone(),
            heuristic_graph: graph,
            start,
            goal,
            profile,
            extrapolator,
            weight: TravelEffortCost::default(),
        }
    }
}

impl<G, H> NegotiationAgent<G, H>
where
    G: Graph,
{
    /// Use a separate graph for heuristic calculation.
    pub fn with_heuristic_graph<H2>(
        self,
        heuristic_graph: SharedGraph<H2>,
    ) -> NegotiationAgent<G, H2> {
        NegotiationAgent {
            name: self.name,
            activity_graph: self.activity_graph,
            heuristic_graph,
            start: self.start,
            goal: self.goal,
            profile: self.profile,
            extrapolator: self.extrapolator,
            weight: self.weight,
        }
    }

    /// Override the travel effort cost weights for this agent.
    pub fn with_weight(mut self, weight: TravelEffortCost) -> Self {
        self.weight = weight;
        self
    }
}

/// Configuration options for [`negotiate_graph`] and [`negotiate_with_options`].
#[derive(Debug, Clone)]
pub struct NegotiationOptions {
    /// Optional queue length limit applied to each low-level SIPP search.
    pub queue_length_limit: Option<usize>,
    /// Focal suboptimality weight for high-level CBS (`>= 1.0`).
    /// `1.0` performs optimal CBS; values `> 1.0` prefer lower-conflict nodes
    /// within `focal_weight * min_cost`.
    pub focal_weight: f64,
    /// Maximum number of CBS node expansions per negotiation group.
    pub max_iterations: usize,
    /// Optional thread-safe cancellation flag checked by both the high-level
    /// CBS loop and every low-level SIPP search.
    pub cancellation: Option<Cancellation>,
    /// Additional background dynamic/static obstacles that all agents must
    /// avoid (for example, trajectories of already-committed traffic).
    pub base_obstacles: Vec<DynamicCircularObstacle<WaypointSE2>>,
    /// Hold duration used when an agent starts at its goal vertex.
    pub hold_duration: Duration,
}

impl Default for NegotiationOptions {
    fn default() -> Self {
        Self {
            queue_length_limit: None,
            focal_weight: 1.0,
            max_iterations: 1000,
            cancellation: None,
            base_obstacles: Vec::new(),
            hold_duration: Duration::from_secs(1),
        }
    }
}

impl NegotiationOptions {
    pub fn with_queue_length_limit(mut self, limit: Option<usize>) -> Self {
        self.queue_length_limit = limit;
        self
    }

    pub fn with_focal_weight(mut self, weight: f64) -> Self {
        self.focal_weight = weight.max(1.0);
        self
    }

    pub fn with_max_iterations(mut self, max_iterations: usize) -> Self {
        self.max_iterations = max_iterations;
        self
    }

    pub fn with_cancellation(mut self, cancellation: Cancellation) -> Self {
        self.cancellation = Some(cancellation);
        self
    }

    pub fn with_base_obstacles(
        mut self,
        obstacles: Vec<DynamicCircularObstacle<WaypointSE2>>,
    ) -> Self {
        self.base_obstacles = obstacles;
        self
    }

    pub fn with_hold_duration(mut self, duration: Duration) -> Self {
        self.hold_duration = duration;
        self
    }
}

pub fn negotiate(
    scenario: &Scenario,
    queue_length_limit: Option<usize>,
) -> Result<
    (
        NegotiationNode<Cell>,
        Vec<NegotiationNode<Cell>>,
        HashMap<usize, String>,
    ),
    NegotiationError<Cell>,
> {
    negotiate_focal(scenario, queue_length_limit, 1.0)
}

pub fn negotiate_focal(
    scenario: &Scenario,
    queue_length_limit: Option<usize>,
    weight: f64,
) -> Result<
    (
        NegotiationNode<Cell>,
        Vec<NegotiationNode<Cell>>,
        HashMap<usize, String>,
    ),
    NegotiationError<Cell>,
> {
    let options = NegotiationOptions::default()
        .with_queue_length_limit(queue_length_limit)
        .with_focal_weight(weight);
    negotiate_with_options(scenario, &options)
}

pub fn negotiate_with_options(
    scenario: &Scenario,
    options: &NegotiationOptions,
) -> Result<
    (
        NegotiationNode<Cell>,
        Vec<NegotiationNode<Cell>>,
        HashMap<usize, String>,
    ),
    NegotiationError<Cell>,
> {
    if options
        .cancellation
        .as_ref()
        .is_some_and(Cancellation::is_cancelled)
    {
        return Err(NegotiationError::Cancelled);
    }

    let cs = scenario.cell_size;
    let mut conflicts = HashMap::new();
    triangular_for(scenario.agents.iter(), |(n_a, a), (n_b, b)| {
        let min_dist = a.radius + b.radius;
        let min_dist_squared = min_dist * min_dist;

        for (cell_a, cell_b) in [
            (a.start_cell(), b.start_cell()),
            (a.goal_cell(), b.goal_cell()),
        ] {
            let pa = cell_a.center_point(cs);
            let pb = cell_b.center_point(cs);
            let dist_squared = (pa - pb).norm_squared();
            if dist_squared < min_dist_squared {
                conflicts.insert(
                    (**n_a).clone().min((*n_b).clone()),
                    (**n_a).clone().max((*n_b).clone()),
                );
            }
        }
    });
    if !conflicts.is_empty() {
        return Err(NegotiationError::ConflictingEndpoints(conflicts));
    }

    let grid = {
        let mut grid = SparseGrid::new(scenario.cell_size);
        let changes: HashMap<_, _> = scenario
            .occupancy
            .iter()
            .flat_map(|(y, row)| row.iter().map(|x| (Cell::new(*x, *y), true)))
            .collect();
        grid.change_cells(&changes);
        grid
    };

    let mut agents = Vec::with_capacity(scenario.agents.len());
    for (name, a) in &scenario.agents {
        if options
            .cancellation
            .as_ref()
            .is_some_and(Cancellation::is_cancelled)
        {
            return Err(NegotiationError::Cancelled);
        }
        let profile = CircularProfile::new(a.radius, 0.0, 0.0)
            .map_err(|err| NegotiationError::PlanningImpossible(format!("{err:?}")))?;
        let accessibility = Arc::new(Accessibility::new(grid.clone(), a.radius));
        let activity = SharedGraph::new(AccessibilityGraph::new(accessibility));
        let extrapolator = DifferentialDriveLineFollow::new(a.speed, a.spin)
            .map_err(|err| NegotiationError::PlanningImpossible(format!("{err:?}")))?;
        agents.push(NegotiationAgent::new(
            name.clone(),
            activity,
            a.make_start(),
            a.make_goal(),
            profile,
            extrapolator,
        ));
    }

    negotiate_graph(&agents, options)
}

/// Run Continuous-Time Conflict-Based Search (CCBS) with focal search and
/// independence detection over an arbitrary graph type `G` (and optional
/// heuristic graph `H`).
///
/// Works with any graph supported by [`SippSE2`], including
/// [`crate::graph::SimpleGraph`] navigation graphs (`Key = usize`) and
/// [`AccessibilityGraph`] occupancy grids (`Key = Cell`).
pub fn negotiate_graph<G, H>(
    agents: &[NegotiationAgent<G, H>],
    options: &NegotiationOptions,
) -> Result<
    (
        NegotiationNode<G::Key>,
        Vec<NegotiationNode<G::Key>>,
        HashMap<usize, String>,
    ),
    NegotiationError<G::Key>,
>
where
    G: Graph + Clone,
    G::Key: Key + Clone,
    G::Vertex: Positioned + MaybeOriented + Debug,
    G::EdgeAttributes: SpeedLimiter + Clone,
    H: Graph<Key = G::Key> + Reversible,
    H::Vertex: Positioned + MaybeOriented,
    H::EdgeAttributes: SpeedLimiter + Clone,
    H::ReversalError: StdError + Send + Sync + 'static,
{
    let cancel = options
        .cancellation
        .clone()
        .unwrap_or_else(Cancellation::new);
    if cancel.is_cancelled() {
        return Err(NegotiationError::Cancelled);
    }

    // Check for conflicting start or goal positions between pairs of agents.
    let mut endpoint_conflicts = HashMap::new();
    triangular_for(agents.iter(), |a, b| {
        let min_dist_squared = a.profile.conflict_distance_squared_for(&b.profile);

        if let (Some(va), Some(vb)) = (
            a.activity_graph.vertex(&a.start.key),
            b.activity_graph.vertex(&b.start.key),
        ) {
            let pa = va.borrow().point();
            let pb = vb.borrow().point();
            if (pa - pb).norm_squared() < min_dist_squared {
                endpoint_conflicts.insert(
                    a.name.clone().min(b.name.clone()),
                    a.name.clone().max(b.name.clone()),
                );
            }
        }

        if let (Some(va), Some(vb)) = (
            a.activity_graph.vertex(&a.goal.key),
            b.activity_graph.vertex(&b.goal.key),
        ) {
            let pa = va.borrow().point();
            let pb = vb.borrow().point();
            if (pa - pb).norm_squared() < min_dist_squared {
                endpoint_conflicts.insert(
                    a.name.clone().min(b.name.clone()),
                    a.name.clone().max(b.name.clone()),
                );
            }
        }
    });
    if !endpoint_conflicts.is_empty() {
        return Err(NegotiationError::ConflictingEndpoints(endpoint_conflicts));
    }

    let name_map: HashMap<usize, String> = agents
        .iter()
        .enumerate()
        .map(|(i, a)| (i, a.name.clone()))
        .collect();

    let profiles: Vec<CircularProfile> = agents.iter().map(|a| a.profile).collect();

    let mut planners = Vec::with_capacity(agents.len());
    for a in agents {
        if cancel.is_cancelled() {
            return Err(NegotiationError::Cancelled);
        }
        let mut dyn_env = DynamicEnvironment::new(a.profile);
        dyn_env
            .obstacles
            .extend(options.base_obstacles.iter().cloned());
        let environment = Arc::new(CcbsEnvironment::new(Arc::new(dyn_env)));
        let sipp = SippSE2::new_sipp_se2(
            a.activity_graph.clone(),
            a.heuristic_graph.clone(),
            a.extrapolator,
            environment,
            a.weight,
        )
        .map_err(|err| NegotiationError::PlanningImpossible(format!("{err:?}")))?;
        planners.push(
            Planner::new(AStarConnect(sipp))
                .with_halting((QueueLengthLimit(options.queue_length_limit), cancel.clone())),
        );
    }

    let mut ideal: Vec<Proposal<G::Key>> = Vec::with_capacity(agents.len());
    for (i, (agent, planner)) in agents.iter().zip(planners.iter()).enumerate() {
        if cancel.is_cancelled() {
            return Err(NegotiationError::Cancelled);
        }
        let mut search = planner
            .plan(agent.start.clone(), agent.goal.clone())
            .map_err(|err| NegotiationError::PlanningImpossible(format!("{err:?}")))?;
        let status = search
            .solve()
            .map_err(|err| NegotiationError::PlanningImpossible(format!("{err:?}")))?;
        let s = match status {
            SearchStatus::Solved(s) => s,
            SearchStatus::Incomplete if cancel.is_cancelled() => {
                return Err(NegotiationError::Cancelled);
            }
            SearchStatus::Impossible | SearchStatus::Incomplete => {
                return Err(NegotiationError::PlanningImpossible(
                    name_map.get(&i).unwrap().clone(),
                ));
            }
        };
        let mt = s
            .make_trajectory_or_hold(options.hold_duration)
            .map_err(|err| NegotiationError::PlanningImpossible(format!("{err:?}")))?
            .with_indefinite_finish_time(true);
        ideal.push(Proposal {
            meta: mt,
            cost: s.total_cost,
        });
    }

    let (mut negotiation_of_agent, mut negotiations) = organize_negotiations(&ideal, &profiles);

    let focal_weight = options.focal_weight.max(1.0);
    let mut closer = NegotiationCloser::<G::Key>::new();
    let mut solution_node: Option<NegotiationNode<G::Key>> = None;
    let mut arena = Vec::new();
    while !negotiations.is_empty() {
        if cancel.is_cancelled() {
            return Err(NegotiationError::Cancelled);
        }

        let base_env = {
            let mut base_env =
                DynamicEnvironment::new(CircularProfile::new(0.0, 0.0, 0.0).unwrap());
            base_env
                .obstacles
                .extend(options.base_obstacles.iter().cloned());
            for i in 0..agents.len() {
                if !negotiation_of_agent.contains_key(&i) {
                    base_env.obstacles.push(
                        DynamicCircularObstacle::new(profiles[i])
                            .with_trajectory(Some(ideal[i].meta.trajectory.clone())),
                    );
                }
            }
            Arc::new(base_env)
        };

        for root in negotiations.values() {
            let mut queue: BTreeSet<QueueEntry<G::Key>> = BTreeSet::new();
            let root = NegotiationNode::from_root(root, &ideal, base_env.clone(), arena.len());
            arena.push(root.clone());
            queue.insert(QueueEntry::new(root));

            let mut solution = None;
            let mut last_replan_error: Option<String> = None;
            let mut iters = 0;
            while !queue.is_empty() {
                if cancel.is_cancelled() {
                    return Err(NegotiationError::Cancelled);
                }

                let mut top = {
                    // SAFETY: We check that queue is not empty at the start of
                    // each loop.
                    let mut best_entry = queue.first().unwrap();

                    let min_f = best_entry.node.cost.0;
                    let threshold = min_f * focal_weight;

                    for entry in queue.iter().take_while(|e| e.node.cost.0 <= threshold) {
                        if entry.node.negotiation.conflicts.len()
                            < best_entry.node.negotiation.conflicts.len()
                        {
                            best_entry = entry;
                        }
                    }

                    let best_id = best_entry.node.id;
                    // SAFETY: best_entry was found inside queue, and queue was
                    // not modified before this function was called, so a node
                    // with this ID must still exist in the queue. Also, all IDs
                    // within the queue are unique.
                    queue
                        .extract_if(.., |entry| entry.node.id == best_id)
                        .next()
                        .unwrap()
                };

                iters += 1;
                if iters > options.max_iterations {
                    // Dump the remaining queue into the node history
                    while let Some(remainder) = queue.pop_first() {
                        arena.push(remainder.node);
                    }

                    break;
                }

                if !closer.close(&top.node) {
                    continue;
                }

                // Sort the conflicts such that we pop the earliest conflict.
                // Using Reverse will put the conflicts in descending order, and
                // then popping the last element will grab the lowest time.
                top.node
                    .negotiation
                    .conflicts
                    .sort_unstable_by_key(|c| Reverse(c.time));
                let next_conflict = match top.node.negotiation.conflicts.pop() {
                    Some(c) => c,
                    None => {
                        // There are no conflicts left, so we have found the
                        // solution for this negotiation.
                        solution = Some(top.node);
                        break;
                    }
                };

                let finish_time = top
                    .node
                    .proposals
                    .values()
                    .max_by_key(|t| t.meta.trajectory.finish_motion_time())
                    .unwrap()
                    .meta
                    .trajectory
                    .finish_motion_time();

                let segments = &next_conflict.segments;
                for (concede, constraint) in
                    [(&segments[0], &segments[1]), (&segments[1], &segments[0])]
                {
                    if cancel.is_cancelled() {
                        return Err(NegotiationError::Cancelled);
                    }

                    let mut environment = top.node.environment.clone();
                    // Insert the new constraint on top of the previous
                    // environment
                    let env_constraint = CcbsConstraint {
                        obstacle: DynamicCircularObstacle::new(profiles[constraint.agent])
                            .with_trajectory(Some(
                                top.node
                                    .proposals
                                    .get(&constraint.agent)
                                    .unwrap()
                                    .meta
                                    .get_trajectory_segment(&constraint.range),
                            )),
                        mask: constraint.agent,
                    };

                    match &concede.range {
                        DecisionRange::Before(s, _) | DecisionRange::After(s, _) => {
                            environment.insert_constraint(
                                (s.key.vertex.clone(), s.key.vertex.clone()),
                                env_constraint.clone(),
                            );
                        }
                        DecisionRange::Between(range) => {
                            environment.insert_constraint(
                                (
                                    range[0].state.key.vertex.clone(),
                                    range[1].state.key.vertex.clone(),
                                ),
                                env_constraint.clone(),
                            );
                        }
                    };

                    let key =
                        NegotiationKey::new(&concede.range, &constraint.range, constraint.agent);

                    // Set the environment to be suitable for the conceding agent
                    environment.overlay_profile(profiles[concede.agent]);
                    environment.set_mask(Some(concede.agent));

                    let agent = &agents[concede.agent];
                    let mut push_failed = |environment, outcome| {
                        let mut failed_node = top.node.clone();
                        failed_node.conceded = Some(concede.agent);
                        failed_node.environment = environment;
                        failed_node.outcome = outcome;
                        arena.push(failed_node);
                    };

                    // Replan for the conceding agent with this constraint added
                    let configured = match planners[concede.agent]
                        .clone()
                        .configure(|config| config.modify_environment(|_| Ok(environment.clone())))
                    {
                        Ok(planner) => planner,
                        Err(err) => {
                            last_replan_error = Some(format!("{err:?}"));
                            push_failed(environment, NodeOutcome::Impossible);
                            continue;
                        }
                    };

                    let mut search = match configured.plan(
                        agent.start.clone(),
                        agent.goal.clone().with_minimum_time(Some(finish_time)),
                    ) {
                        Ok(search) => search,
                        Err(err) => {
                            last_replan_error = Some(format!("{err:?}"));
                            push_failed(environment, NodeOutcome::Impossible);
                            continue;
                        }
                    };

                    let solution = match search.solve() {
                        Ok(SearchStatus::Solved(solution)) => solution,
                        Ok(SearchStatus::Incomplete) if cancel.is_cancelled() => {
                            return Err(NegotiationError::Cancelled);
                        }
                        Ok(SearchStatus::Impossible) => {
                            push_failed(environment, NodeOutcome::Impossible);
                            continue;
                        }
                        Err(err) => {
                            last_replan_error = Some(format!("{err:?}"));
                            push_failed(environment, NodeOutcome::Impossible);
                            continue;
                        }
                        Ok(SearchStatus::Incomplete) => {
                            push_failed(environment, NodeOutcome::Incomplete);
                            continue;
                        }
                    };

                    let mt = match solution
                        .make_trajectory_or_hold::<WaypointSE2>(options.hold_duration)
                    {
                        Ok(mt) => mt.with_indefinite_finish_time(true),
                        Err(err) => {
                            last_replan_error = Some(format!("{err:?}"));
                            push_failed(environment, NodeOutcome::Impossible);
                            continue;
                        }
                    };
                    let cost = solution.total_cost;

                    let mut proposals = top.node.proposals.clone();
                    proposals.insert(concede.agent, Proposal { meta: mt, cost });
                    let conflicts = find_conflicts(&proposals, &profiles);

                    let node = top.node.fork(
                        conflicts,
                        proposals,
                        environment,
                        key,
                        Some(concede.agent),
                        arena.len(),
                    );
                    arena.push(node.clone());
                    queue.insert(QueueEntry::new(node));
                }
            }

            if let Some(solution) = solution {
                for (i, mt) in &solution.proposals {
                    ideal[*i] = mt.clone();
                }
                solution_node = Some(solution);
            } else if let Some(err) = last_replan_error {
                return Err(NegotiationError::PlanningImpossible(err));
            } else {
                // TODO(@mxgrey): Consider re-running the negotiation but
                // without the base environment in order to identify which other
                // agents need to be pulled into the negotiation.
                // Even better would be to queue up those nodes as backup nodes
                // in a lower priority queue running in parallel, then use the
                // outcome if a solution cannot be found.
                return Err(NegotiationError::PlanningFailed((arena, name_map)));
            }
        }

        (negotiation_of_agent, negotiations) =
            reconsider_negotiations(&ideal, &profiles, negotiation_of_agent, negotiations);
    }

    if solution_node.is_none() {
        let mut base_env = DynamicEnvironment::new(CircularProfile::new(0.0, 0.0, 0.0).unwrap());
        base_env
            .obstacles
            .extend(options.base_obstacles.iter().cloned());
        let fake = NegotiationNode::from_root(
            &Negotiation {
                conflicts: vec![],
                participants: vec![],
            },
            &ideal,
            Arc::new(base_env),
            0,
        );

        solution_node = Some(fake);
    }

    if let Some(node) = &mut solution_node {
        for (i, proposal) in ideal.iter().enumerate() {
            if let std::collections::hash_map::Entry::Vacant(vacant) = node.proposals.entry(i) {
                vacant.insert(proposal.clone());
            }
        }
    }

    Ok((solution_node.unwrap(), arena, name_map))
}

#[derive(Debug, Clone)]
pub struct Proposal<K = Cell> {
    pub meta: MetaTrajectory<WaypointSE2, StateSippSE2<K>>,
    pub cost: Cost<f64>,
}

#[derive(Debug, Clone, Copy, Hash, Eq, PartialEq)]
pub struct NegotiationKey<K = Cell> {
    pub concede: (K, K, i64),
    pub constraint: (K, K, i64),
    pub mask: usize,
}

impl<K: Clone> NegotiationKey<K> {
    pub fn new(
        concede: &DecisionRange<StateSippSE2<K>>,
        constraint: &DecisionRange<StateSippSE2<K>>,
        mask: usize,
    ) -> Self {
        let res = 1e3 as i64;
        let concede = (
            concede.initial_state().key.vertex.clone(),
            concede.final_state().key.vertex.clone(),
            concede.initial_state().waypoint.time,
        );
        let constraint = (
            constraint.initial_state().key.vertex.clone(),
            constraint.final_state().key.vertex.clone(),
            constraint.initial_state().waypoint.time,
        );
        Self {
            concede: (concede.0, concede.1, concede.2.nanos_since_zero / res),
            constraint: (
                constraint.0,
                constraint.1,
                constraint.2.nanos_since_zero / res,
            ),
            mask,
        }
    }
}

#[derive(Debug, Clone)]
pub struct NegotiationCloser<K = Cell> {
    pub closed_set: HashMap<NegotiationKey<K>, HashSet<usize>>,
    node_key_counts: HashMap<usize, usize>,
}

impl<K: Clone + Eq + Hash> Default for NegotiationCloser<K> {
    fn default() -> Self {
        Self::new()
    }
}

impl<K: Clone + Eq + Hash> NegotiationCloser<K> {
    pub fn new() -> Self {
        Self {
            closed_set: Default::default(),
            node_key_counts: Default::default(),
        }
    }

    pub fn status<'a>(&'a self, node: &NegotiationNode<K>) -> ClosedStatus<'a, ()> {
        let mut key_iter = node.keys.iter();
        let Some(first_key) = key_iter.next() else {
            return ClosedStatus::Open;
        };

        let expected_len = node.keys.len();
        let mut candidates: HashSet<usize> = self
            .closed_set
            .get(first_key)
            .into_iter()
            .flatten()
            .copied()
            .filter(|id| self.node_key_counts.get(id) == Some(&expected_len))
            .collect();

        for next_key in key_iter {
            if candidates.is_empty() {
                break;
            }

            let Some(new_candidates) = self.closed_set.get(next_key) else {
                return ClosedStatus::Open;
            };
            candidates.retain(|c| new_candidates.contains(c));
        }

        if candidates.is_empty() {
            ClosedStatus::Open
        } else {
            ClosedStatus::Closed(&())
        }
    }

    pub fn close(&mut self, node: &NegotiationNode<K>) -> bool {
        if self.status(node).is_closed() {
            return false;
        }

        self.node_key_counts.insert(node.id, node.keys.len());
        for key in &node.keys {
            self.closed_set
                .entry(key.clone())
                .or_default()
                .insert(node.id);
        }

        true
    }
}

#[derive(Debug, Clone)]
pub struct NegotiationNode<K = Cell> {
    /// Basic info about this negotiation
    pub negotiation: Negotiation<K>,
    /// What participant trajectories have been completed. When these are all
    /// conflict-free then we have found a solution.
    pub proposals: HashMap<usize, Proposal<K>>,
    /// The environment that was used to reach this node. The overlay contains
    /// the accumulated constraints for this node, inserted as obstacles in the
    /// overlay.
    pub environment: CcbsEnvironment<WaypointSE2, K>,
    pub keys: HashSet<NegotiationKey<K>>,
    pub conceded: Option<usize>,
    pub cost: Cost<f64>,
    pub depth: usize,
    pub outcome: NodeOutcome,
    pub id: usize,
    pub parent: Option<usize>,
}

#[derive(Clone, Copy, Debug)]
pub enum NodeOutcome {
    Success,
    Impossible,
    Incomplete,
}

impl<K: Clone + Eq + Hash> NegotiationNode<K> {
    fn from_root(
        root: &Negotiation<K>,
        ideal: &[Proposal<K>],
        base_env: Arc<DynamicEnvironment<WaypointSE2>>,
        id: usize,
    ) -> Self {
        let cost = ideal
            .iter()
            .fold(Cost(0.0), |cost, proposal| cost + proposal.cost);
        Self {
            negotiation: root.clone(),
            proposals: root
                .participants
                .iter()
                .map(|i| (*i, ideal[*i].clone()))
                .collect(),
            environment: CcbsEnvironment::new(base_env),
            conceded: None,
            keys: HashSet::new(),
            cost,
            depth: 0,
            outcome: NodeOutcome::Success,
            id,
            parent: None,
        }
    }

    fn fork(
        &self,
        conflicts: Vec<Conflict<K>>,
        proposals: HashMap<usize, Proposal<K>>,
        environment: CcbsEnvironment<WaypointSE2, K>,
        key: NegotiationKey<K>,
        conceded: Option<usize>,
        id: usize,
    ) -> Self {
        let cost = proposals
            .values()
            .fold(Cost(0.0), |cost, proposal| cost + proposal.cost);
        let mut keys = self.keys.clone();
        keys.insert(key);
        NegotiationNode {
            negotiation: Negotiation {
                conflicts,
                participants: self.negotiation.participants.clone(),
            },
            proposals,
            environment,
            conceded,
            cost,
            keys,
            depth: self.depth + 1,
            outcome: self.outcome,
            id,
            parent: Some(self.id),
        }
    }
}

#[derive(Clone)]
struct QueueEntry<K> {
    node: NegotiationNode<K>,
}

impl<K> PartialOrd for QueueEntry<K> {
    fn partial_cmp(&self, other: &Self) -> Option<std::cmp::Ordering> {
        Some(self.cmp(other))
    }
}

impl<K> PartialEq for QueueEntry<K> {
    fn eq(&self, other: &Self) -> bool {
        self.node.id == other.node.id
    }
}

impl<K> Ord for QueueEntry<K> {
    fn cmp(&self, other: &Self) -> std::cmp::Ordering {
        self.node
            .cost
            .cmp(&other.node.cost)
            .then_with(|| Reverse(self.node.depth).cmp(&Reverse(other.node.depth)))
            .then_with(|| self.node.id.cmp(&other.node.id))
    }
}
impl<K> Eq for QueueEntry<K> {}

impl<K> QueueEntry<K> {
    fn new(node: NegotiationNode<K>) -> Self {
        Self { node }
    }
}

#[derive(Debug, Clone)]
pub struct Negotiation<K = Cell> {
    /// Conflicts that were identified for this state of the negotiation
    pub conflicts: Vec<Conflict<K>>,
    /// All agents that need to participate in the negotiation
    pub participants: Vec<usize>,
}

impl<K> Default for Negotiation<K> {
    fn default() -> Self {
        Self {
            conflicts: Vec::new(),
            participants: Vec::new(),
        }
    }
}

#[derive(Clone, Copy)]
pub struct Conflict<K = Cell> {
    pub time: TimePoint,
    pub segments: [Segment<K>; 2],
}

impl<K: Debug> std::fmt::Debug for Conflict<K> {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("Conflict")
            .field("time", &self.time.as_secs_f64())
            .field("segments", &self.segments)
            .finish()
    }
}

pub type SippDecisionRange<K = Cell> = DecisionRange<StateSippSE2<K>>;
pub type DecisionRangePair<K = Cell> = (SippDecisionRange<K>, SippDecisionRange<K>);

#[derive(Debug, Clone, Copy)]
pub struct Segment<K = Cell> {
    pub agent: usize,
    pub range: SippDecisionRange<K>,
}

/// Find the earliest pairwise conflict for every conflicting pair of proposals.
pub fn find_conflicts<K: Clone>(
    proposals: &HashMap<usize, Proposal<K>>,
    profiles: &[CircularProfile],
) -> Vec<Conflict<K>> {
    let mut conflicts = Vec::new();
    triangular_for(
        proposals.iter().map(|(i, p)| (i, &p.meta)),
        |(i_a, mt_a), (i_b, mt_b)| {
            let profile_a = profiles.get(**i_a).unwrap();
            let profile_b = profiles.get(*i_b).unwrap();
            let (range_a, range_b) = match find_first_conflict(mt_a, profile_a, mt_b, profile_b) {
                Some(r) => r,
                None => return,
            };

            conflicts.push(Conflict {
                time: TimePoint::min(
                    mt_a.decision_start_time(&range_a),
                    mt_b.decision_start_time(&range_b),
                ),
                segments: [
                    Segment {
                        agent: **i_a,
                        range: range_a,
                    },
                    Segment {
                        agent: *i_b,
                        range: range_b,
                    },
                ],
            });
        },
    );

    conflicts
}

fn organize_negotiations<K: Clone>(
    ideal: &[Proposal<K>],
    profiles: &[CircularProfile],
) -> (HashMap<usize, usize>, HashMap<usize, Negotiation<K>>) {
    let mut next_conflict_id = 0;
    let mut negotiation_of_agent: HashMap<usize, usize> = HashMap::new();
    let mut negotiations: HashMap<usize, Negotiation<K>> = HashMap::new();
    triangular_for(
        ideal
            .iter()
            .map(|p| &p.meta)
            .zip(profiles.iter())
            .enumerate(),
        |(i_a, (mt_a, profile_a)), (i_b, (mt_b, profile_b))| {
            let (range_a, range_b) = match find_first_conflict(*mt_a, *profile_a, mt_b, profile_b) {
                Some(r) => r,
                None => return,
            };

            // Check if either agent is already in a conflict
            let conflict_id_a = negotiation_of_agent.get(i_a).cloned();
            let conflict_id_b = negotiation_of_agent.get(&i_b).cloned();
            let conflict_id = if let (Some(conflict_id_a), Some(conflict_id_b)) =
                (conflict_id_a, conflict_id_b)
            {
                // Pick the smaller id to merge both into.
                let conflict_id = usize::min(conflict_id_a, conflict_id_b);
                let acquire_id = usize::max(conflict_id_a, conflict_id_b);
                let info = negotiations.remove(&acquire_id).unwrap();
                for c in &info.conflicts {
                    for w in &c.segments {
                        negotiation_of_agent.insert(w.agent, conflict_id);
                    }
                }
                negotiations
                    .entry(conflict_id)
                    .or_default()
                    .conflicts
                    .extend(info.conflicts);

                conflict_id
            } else if let Some(conflict_id_a) = conflict_id_a {
                conflict_id_a
            } else if let Some(conflict_id_b) = conflict_id_b {
                conflict_id_b
            } else {
                let conflict_id = next_conflict_id;
                next_conflict_id += 1;
                conflict_id
            };

            negotiation_of_agent.insert(*i_a, conflict_id);
            negotiation_of_agent.insert(i_b, conflict_id);
            negotiations
                .entry(conflict_id)
                .or_default()
                .conflicts
                .push(Conflict {
                    time: TimePoint::min(
                        mt_a.decision_start_time(&range_a),
                        mt_b.decision_start_time(&range_b),
                    ),
                    segments: [
                        Segment {
                            agent: *i_a,
                            range: range_a,
                        },
                        Segment {
                            agent: i_b,
                            range: range_b,
                        },
                    ],
                });
        },
    );

    for negotiation in negotiations.values_mut() {
        negotiation.participants = negotiation
            .conflicts
            .iter()
            .flat_map(|c| c.segments.iter().map(|s| s.agent))
            .collect();
        negotiation.participants.sort_unstable();
        negotiation.participants.dedup();
    }

    (negotiation_of_agent, negotiations)
}

fn reconsider_negotiations<K: Clone>(
    base: &[Proposal<K>],
    profiles: &[CircularProfile],
    previous_negotiation_of_agent: HashMap<usize, usize>,
    previous_negotiations: HashMap<usize, Negotiation<K>>,
) -> (HashMap<usize, usize>, HashMap<usize, Negotiation<K>>) {
    let (mut new_negotiation_of_agent, mut new_negotiations) =
        organize_negotiations(base, profiles);

    // Now that we've negotiated away some conflicts, check if any new conflicts
    // have been formed and pull all newly conflicting agents together into a
    // larger negotiation.

    // Key: ID of an old negotiation
    // Value: IDs of the new negotiations that ought to contain the participants
    // of the old negotiations.
    let mut merge_old_negotiation_into_new: HashMap<usize, HashSet<usize>> = HashMap::new();
    for (i, negotiation) in &new_negotiations {
        for agent in &negotiation.participants {
            let Some(n_prev) = previous_negotiation_of_agent.get(agent).cloned() else {
                continue;
            };
            merge_old_negotiation_into_new
                .entry(n_prev)
                .or_default()
                .insert(*i);
        }
    }

    let mut merge_new_negotiation_into: HashMap<usize, usize> = HashMap::new();
    for overlapping in merge_old_negotiation_into_new.values() {
        let merge_all_into = 'merge: {
            // Find if one of them is already supposed to merge into another
            for i in overlapping {
                if let Some(i_into) = merge_new_negotiation_into.get(i) {
                    break 'merge *i_into;
                }
            }

            // None of them is being merged into a new negotiation yet, so pick
            // the smallest value.
            overlapping.iter().min().cloned().unwrap()
        };

        for i in overlapping {
            if let Some(prev_parent) = merge_new_negotiation_into.get(i).copied() {
                assert!(
                    !merge_new_negotiation_into.contains_key(&prev_parent),
                    "Inconsistent merge parent {prev_parent}: {merge_new_negotiation_into:?}"
                );

                if prev_parent != merge_all_into {
                    merge_new_negotiation_into.insert(prev_parent, merge_all_into);
                }
            }

            if *i == merge_all_into {
                merge_new_negotiation_into.remove(&merge_all_into);
            } else {
                merge_new_negotiation_into.insert(*i, merge_all_into);
            }
        }
    }

    let mut count = 0;
    let mut inconsistent = true;
    while inconsistent {
        count += 1;
        assert!(
            count <= 1_000_000,
            "Unable to achieve a consistent renegotiation: {merge_new_negotiation_into:?}"
        );

        inconsistent = false;
        let mut redirect = Vec::new();
        for (from_i, to_i) in &merge_new_negotiation_into {
            if let Some(redirect_i) = merge_new_negotiation_into.get(to_i) {
                inconsistent = true;
                redirect.push((*from_i, *redirect_i));
            }
        }

        for (from_i, redirect_i) in redirect {
            merge_new_negotiation_into.insert(from_i, redirect_i);
        }
    }

    for (merge_from, merge_into) in &merge_new_negotiation_into {
        let merge_from_n = new_negotiations.remove(merge_from).unwrap();
        let merge_into_n = new_negotiations.get_mut(merge_into).unwrap();
        merge_into_n.conflicts.extend(merge_from_n.conflicts);
        merge_into_n.participants.extend(merge_from_n.participants);
        merge_into_n.participants.sort_unstable();
        merge_into_n.participants.dedup();
    }

    for (old_i, into_negotiations) in &merge_old_negotiation_into_new {
        if let Some(new_n) = into_negotiations.iter().next() {
            let merge_into = if let Some(redirect_n) = merge_new_negotiation_into.get(new_n) {
                *redirect_n
            } else {
                *new_n
            };

            let old_n = previous_negotiations.get(old_i).unwrap();
            let merge_into_n = new_negotiations.get_mut(&merge_into).unwrap();
            merge_into_n
                .participants
                .extend(old_n.participants.iter().copied());
            merge_into_n.participants.sort_unstable();
            merge_into_n.participants.dedup();
        }
    }

    for (i, n) in &new_negotiations {
        for p in &n.participants {
            new_negotiation_of_agent.insert(*p, *i);
        }
    }

    (new_negotiation_of_agent, new_negotiations)
}

pub fn find_first_conflict<K: Clone>(
    mt_a: &MetaTrajectory<WaypointSE2, StateSippSE2<K>>,
    profile_a: &CircularProfile,
    mt_b: &MetaTrajectory<WaypointSE2, StateSippSE2<K>>,
    profile_b: &CircularProfile,
) -> Option<DecisionRangePair<K>> {
    let (traj_a, traj_b) = (&mt_a.trajectory, &mt_b.trajectory);

    if !BoundingBox::for_trajectory(profile_a, traj_a)
        .overlaps(Some(BoundingBox::for_trajectory(profile_b, traj_b)))
    {
        return None;
    }

    if let Some(r) = find_pre_initial_conflict(mt_a, profile_a, mt_b, profile_b) {
        return Some(r);
    }

    let mut iter_a = traj_a.iter().pairs().enumerate();
    let mut iter_b = traj_b.iter().pairs().enumerate();
    let mut next_a = iter_a.next();
    let mut next_b = iter_b.next();
    let mut bb_a: Option<BoundingBox> = None;
    let mut bb_b: Option<BoundingBox> = None;
    let conflict_distance_squared = profile_a.conflict_distance_squared_for(profile_b);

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
            conflict_distance_squared,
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

    if let Some(r) = find_post_finish_conflict(mt_a, profile_a, mt_b, profile_b) {
        return Some(r);
    }

    None
}

fn find_pre_initial_conflict<K: Clone>(
    mt_a: &MetaTrajectory<WaypointSE2, StateSippSE2<K>>,
    profile_a: &CircularProfile,
    mt_b: &MetaTrajectory<WaypointSE2, StateSippSE2<K>>,
    profile_b: &CircularProfile,
) -> Option<DecisionRangePair<K>> {
    let (mt_a, profile_a, wp_b, profile_b, swapped) = {
        if mt_a.trajectory.initial_motion_time() < mt_b.trajectory.initial_motion_time() {
            (
                mt_a,
                profile_a,
                *mt_b.trajectory.initial_motion(),
                profile_b,
                false,
            )
        } else if mt_b.trajectory.initial_motion_time() < mt_a.trajectory.initial_motion_time() {
            (
                mt_b,
                profile_b,
                *mt_a.trajectory.initial_motion(),
                profile_a,
                true,
            )
        } else {
            return None;
        }
    };

    let (i_a, t0) =
        find_spillover_conflict(mt_a.trajectory.iter(), profile_a, wp_b, profile_b, false)?;

    let mut range_a = mt_a.get_decision_range(i_a);
    let mut range_b = DecisionRange::Before(mt_b.initial_state.clone(), t0);
    if swapped {
        std::mem::swap(&mut range_a, &mut range_b);
    }

    Some((range_a, range_b))
}

fn find_post_finish_conflict<K: Clone>(
    mt_a: &MetaTrajectory<WaypointSE2, StateSippSE2<K>>,
    profile_a: &CircularProfile,
    mt_b: &MetaTrajectory<WaypointSE2, StateSippSE2<K>>,
    profile_b: &CircularProfile,
) -> Option<DecisionRangePair<K>> {
    let (mt_a, profile_a, mt_b, profile_b, swapped) = {
        if mt_b.trajectory.finish_motion_time() < mt_a.trajectory.finish_motion_time() {
            (mt_a, profile_a, mt_b, profile_b, false)
        } else if mt_a.trajectory.finish_motion_time() < mt_b.trajectory.finish_motion_time() {
            (mt_b, profile_b, mt_a, profile_a, true)
        } else {
            return None;
        }
    };

    let wp_b = *mt_b.trajectory.finish_motion();

    let (i_a, tf) =
        find_spillover_conflict(mt_a.trajectory.iter(), profile_a, wp_b, profile_b, true)?;

    let mut range_a = mt_a.get_decision_range(i_a);
    let mut range_b = DecisionRange::After(mt_b.final_state.clone(), tf);
    if swapped {
        std::mem::swap(&mut range_a, &mut range_b);
    }

    Some((range_a, range_b))
}

fn find_spillover_conflict(
    iter_a: TrajectoryIter<WaypointSE2>,
    profile_a: &CircularProfile,
    wp_b: WaypointSE2,
    profile_b: &CircularProfile,
    // If trailing is true that means we're looking at the indefinite ending of a trajectory.
    // If trailing is false that means we're looking at the indefinite beginning of a trajectory.
    trailing: bool,
) -> Option<(usize, TimePoint)> {
    let bb_b = BoundingBox::for_point(wp_b.point()).inflated_by(profile_b.footprint_radius());
    let wp_b: WaypointR2 = wp_b.into();
    let conflict_distance_squared = profile_a.conflict_distance_squared_for(profile_b);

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
            conflict_distance_squared,
        ) {
            return Some((i_a, t));
        }
    }

    None
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{
        graph::SimpleGraph,
        motion::{
            r2::Point,
            se2::{Orientation, WaypointSE2},
            Trajectory,
        },
    };

    fn make_cross_graph() -> SharedGraph<SimpleGraph<Point, ()>> {
        // 5-node cross:
        //        3 (0, 3)
        //          |
        // 0 (-3,0)-2(0,0)-1 (3,0)
        //          |
        //        4 (0,-3)
        let vertices = vec![
            Point::new(-3.0, 0.0),
            Point::new(3.0, 0.0),
            Point::new(0.0, 0.0),
            Point::new(0.0, 3.0),
            Point::new(0.0, -3.0),
        ];
        let mut edges = vec![vec![]; vertices.len()];
        for &(a, b) in &[(0, 2), (2, 1), (4, 2), (2, 3)] {
            edges[a].push((b, ()));
            edges[b].push((a, ()));
        }
        SharedGraph::new(SimpleGraph::new(vertices, edges))
    }

    #[test]
    fn test_negotiate_graph_crossing_agents() {
        let graph = make_cross_graph();
        let profile = CircularProfile::new(0.45, 0.0, 0.0).unwrap();
        let extrapolator = DifferentialDriveLineFollow::new(1.0, 180_f64.to_radians()).unwrap();

        let agents = vec![
            NegotiationAgent::new(
                "eastbound",
                graph.clone(),
                StartSE2 {
                    time: TimePoint::zero(),
                    key: 0,
                    orientation: Orientation::from_angle(0.0),
                },
                GoalSE2::new(1),
                profile,
                extrapolator,
            ),
            NegotiationAgent::new(
                "northbound",
                graph.clone(),
                StartSE2 {
                    time: TimePoint::zero(),
                    key: 4,
                    orientation: Orientation::from_angle(std::f64::consts::FRAC_PI_2),
                },
                GoalSE2::new(3),
                profile,
                extrapolator,
            ),
        ];

        let options = NegotiationOptions::default()
            .with_queue_length_limit(Some(5_000))
            .with_max_iterations(200);
        let (sol, _arena, name_map) = negotiate_graph(&agents, &options).expect("should solve");

        assert_eq!(sol.proposals.len(), 2);
        assert_eq!(name_map.get(&0).map(String::as_str), Some("eastbound"));
        assert_eq!(name_map.get(&1).map(String::as_str), Some("northbound"));

        // Verify the final proposals are completely conflict-free.
        let profiles = vec![profile; 2];
        assert!(find_conflicts(&sol.proposals, &profiles).is_empty());
    }

    #[test]
    fn test_negotiate_graph_directed_loop() {
        // Directed 4-node square loop: 0 -> 1 -> 2 -> 3 -> 0
        let vertices = vec![
            Point::new(0.0, 0.0),
            Point::new(3.0, 0.0),
            Point::new(3.0, 3.0),
            Point::new(0.0, 3.0),
        ];
        let edges = vec![vec![(1, ())], vec![(2, ())], vec![(3, ())], vec![(0, ())]];
        let graph = SharedGraph::new(SimpleGraph::new(vertices, edges));
        let profile = CircularProfile::new(0.45, 0.0, 0.0).unwrap();
        let extrapolator = DifferentialDriveLineFollow::new(1.0, 180_f64.to_radians()).unwrap();

        let agents = vec![
            NegotiationAgent::new(
                "a",
                graph.clone(),
                StartSE2 {
                    time: TimePoint::zero(),
                    key: 0,
                    orientation: Orientation::from_angle(0.0),
                },
                GoalSE2::new(2),
                profile,
                extrapolator,
            ),
            NegotiationAgent::new(
                "b",
                graph.clone(),
                StartSE2 {
                    time: TimePoint::zero(),
                    key: 1,
                    orientation: Orientation::from_angle(std::f64::consts::FRAC_PI_2),
                },
                GoalSE2::new(3),
                profile,
                extrapolator,
            ),
        ];

        let (sol, _, _) =
            negotiate_graph(&agents, &NegotiationOptions::default()).expect("should solve");
        let profiles = vec![profile; 2];
        assert!(find_conflicts(&sol.proposals, &profiles).is_empty());
    }

    #[test]
    fn test_negotiate_graph_cancelled() {
        let graph = make_cross_graph();
        let profile = CircularProfile::new(0.45, 0.0, 0.0).unwrap();
        let extrapolator = DifferentialDriveLineFollow::new(1.0, 180_f64.to_radians()).unwrap();

        let agents = vec![NegotiationAgent::new(
            "a",
            graph,
            StartSE2 {
                time: TimePoint::zero(),
                key: 0,
                orientation: Orientation::from_angle(0.0),
            },
            GoalSE2::new(1),
            profile,
            extrapolator,
        )];

        let cancel = Cancellation::new();
        cancel.cancel();
        let options = NegotiationOptions::default().with_cancellation(cancel);

        let result = negotiate_graph(&agents, &options);
        assert!(matches!(result, Err(NegotiationError::Cancelled)));
    }

    #[test]
    fn test_negotiate_graph_conflicting_endpoints() {
        let graph = make_cross_graph();
        let profile = CircularProfile::new(0.45, 0.0, 0.0).unwrap();
        let extrapolator = DifferentialDriveLineFollow::new(1.0, 180_f64.to_radians()).unwrap();

        // Both agents share the same goal vertex 2.
        let agents = vec![
            NegotiationAgent::new(
                "a",
                graph.clone(),
                StartSE2 {
                    time: TimePoint::zero(),
                    key: 0,
                    orientation: Orientation::from_angle(0.0),
                },
                GoalSE2::new(2),
                profile,
                extrapolator,
            ),
            NegotiationAgent::new(
                "b",
                graph,
                StartSE2 {
                    time: TimePoint::zero(),
                    key: 1,
                    orientation: Orientation::from_angle(0.0),
                },
                GoalSE2::new(2),
                profile,
                extrapolator,
            ),
        ];

        let result = negotiate_graph(&agents, &NegotiationOptions::default());
        assert!(matches!(
            result,
            Err(NegotiationError::ConflictingEndpoints(_))
        ));
    }

    #[test]
    fn test_negotiate_graph_with_base_obstacle() {
        // Two routes from 0 (0,0) to 3 (6,0):
        //   direct via 1 (3,0)
        //   detour via 2 (3,3)
        let vertices = vec![
            Point::new(0.0, 0.0),
            Point::new(3.0, 0.0),
            Point::new(3.0, 3.0),
            Point::new(6.0, 0.0),
        ];
        let mut edges = vec![vec![]; vertices.len()];
        for &(a, b) in &[(0, 1), (1, 3), (0, 2), (2, 3)] {
            edges[a].push((b, ()));
            edges[b].push((a, ()));
        }
        let graph = SharedGraph::new(SimpleGraph::new(vertices, edges));
        let profile = CircularProfile::new(0.45, 0.0, 0.0).unwrap();
        let extrapolator = DifferentialDriveLineFollow::new(1.0, 180_f64.to_radians()).unwrap();

        // Place an indefinite static obstacle at vertex 1 (3, 0).
        let blocker_traj = Trajectory::from_iter([
            WaypointSE2::new(TimePoint::zero(), 3.0, 0.0, 0.0),
            WaypointSE2::new(TimePoint::from_secs_f64(1.0), 3.0, 0.0, 0.0),
        ])
        .unwrap()
        .with_indefinite_initial_time(true)
        .with_indefinite_finish_time(true);
        let blocker = DynamicCircularObstacle::new(profile).with_trajectory(Some(blocker_traj));

        let agents = vec![NegotiationAgent::new(
            "a",
            graph,
            StartSE2 {
                time: TimePoint::zero(),
                key: 0,
                orientation: Orientation::from_angle(0.0),
            },
            GoalSE2::new(3),
            profile,
            extrapolator,
        )];

        let options = NegotiationOptions::default().with_base_obstacles(vec![blocker]);
        let (sol, _, _) = negotiate_graph(&agents, &options).expect("should detour around blocker");
        let visited_detour = sol.proposals[&0]
            .meta
            .trajectory
            .iter()
            .any(|wp| (wp.point() - Point::new(3.0, 3.0)).norm() < 1e-3);
        assert!(visited_detour, "agent should detour through (3, 3)");
    }

    #[test]
    fn test_negotiate_graph_with_base_obstacle_during_cbs() {
        // Two crossing agents that force CBS negotiation, plus a static base
        // obstacle at vertex 5 (3, 0) that sits on the lower bypass route.
        //
        //   0 (0, 3) --- 1 (3, 3) --- 2 (6, 3)
        //      |            |            |
        //   3 (0, 0) --- 5 (3, 0) --- 4 (6, 0)
        //      |            |            |
        //   6 (0,-3) --- 7 (3,-3) --- 8 (6,-3)
        let vertices = vec![
            Point::new(0.0, 3.0),
            Point::new(3.0, 3.0),
            Point::new(6.0, 3.0),
            Point::new(0.0, 0.0),
            Point::new(6.0, 0.0),
            Point::new(3.0, 0.0),
            Point::new(0.0, -3.0),
            Point::new(3.0, -3.0),
            Point::new(6.0, -3.0),
        ];
        let mut edges = vec![vec![]; vertices.len()];
        for &(a, b) in &[
            (0, 1),
            (1, 2),
            (3, 5),
            (5, 4),
            (6, 7),
            (7, 8),
            (0, 3),
            (3, 6),
            (1, 5),
            (5, 7),
            (2, 4),
            (4, 8),
        ] {
            edges[a].push((b, ()));
            edges[b].push((a, ()));
        }
        let graph = SharedGraph::new(SimpleGraph::new(vertices, edges));
        let profile = CircularProfile::new(0.45, 0.0, 0.0).unwrap();
        let extrapolator = DifferentialDriveLineFollow::new(1.0, 180_f64.to_radians()).unwrap();

        let blocker_pos = Point::new(3.0, 0.0);
        let blocker_traj = Trajectory::from_iter([
            WaypointSE2::new(TimePoint::zero(), blocker_pos.x, blocker_pos.y, 0.0),
            WaypointSE2::new(
                TimePoint::from_secs_f64(1.0),
                blocker_pos.x,
                blocker_pos.y,
                0.0,
            ),
        ])
        .unwrap()
        .with_indefinite_initial_time(true)
        .with_indefinite_finish_time(true);
        let blocker = DynamicCircularObstacle::new(profile).with_trajectory(Some(blocker_traj));

        // Agent 0 and Agent 1 swap along the top row (0 <-> 2), forcing CBS
        // negotiation. Without the fix in NegotiationNode::from_root, participant
        // index 0 would mask out `base_obstacles[0]` at (3, 0) during CBS.
        let agents = vec![
            NegotiationAgent::new(
                "eastbound",
                graph.clone(),
                StartSE2 {
                    time: TimePoint::zero(),
                    key: 0,
                    orientation: Orientation::from_angle(0.0),
                },
                GoalSE2::new(2),
                profile,
                extrapolator,
            ),
            NegotiationAgent::new(
                "westbound",
                graph,
                StartSE2 {
                    time: TimePoint::zero(),
                    key: 2,
                    orientation: Orientation::from_angle(std::f64::consts::PI),
                },
                GoalSE2::new(0),
                profile,
                extrapolator,
            ),
        ];

        let options = NegotiationOptions::default()
            .with_queue_length_limit(Some(5_000))
            .with_max_iterations(200)
            .with_base_obstacles(vec![blocker]);
        let (sol, arena, _) =
            negotiate_graph(&agents, &options).expect("should solve around base obstacle");
        assert!(
            !arena.is_empty(),
            "agents should have negotiated through CBS"
        );
        let profiles = vec![profile; 2];
        assert!(find_conflicts(&sol.proposals, &profiles).is_empty());

        let min_clearance = profile.footprint_radius() * 2.0 - 1e-3;
        for (idx, proposal) in &sol.proposals {
            for wp in proposal.meta.trajectory.iter() {
                let dist = (wp.point() - blocker_pos).norm();
                assert!(
                    dist >= min_clearance,
                    "agent {idx} collided with base_obstacle at {:?} (dist={dist:.3})",
                    wp.point()
                );
            }
        }
    }

    #[test]
    fn test_negotiate_graph_conflicting_starts_different_times() {
        let graph = make_cross_graph();
        let profile = CircularProfile::new(0.45, 0.0, 0.0).unwrap();
        let extrapolator = DifferentialDriveLineFollow::new(1.0, 180_f64.to_radians()).unwrap();

        // Both agents share start vertex 0, even though their start times differ.
        let agents = vec![
            NegotiationAgent::new(
                "early",
                graph.clone(),
                StartSE2 {
                    time: TimePoint::zero(),
                    key: 0,
                    orientation: Orientation::from_angle(0.0),
                },
                GoalSE2::new(1),
                profile,
                extrapolator,
            ),
            NegotiationAgent::new(
                "late",
                graph,
                StartSE2 {
                    time: TimePoint::from_secs_f64(5.0),
                    key: 0,
                    orientation: Orientation::from_angle(0.0),
                },
                GoalSE2::new(3),
                profile,
                extrapolator,
            ),
        ];

        let result = negotiate_graph(&agents, &NegotiationOptions::default());
        assert!(matches!(
            result,
            Err(NegotiationError::ConflictingEndpoints(_))
        ));
    }

    #[test]
    fn test_planner_cancellation_mid_search() {
        let graph = make_cross_graph();
        let profile = CircularProfile::new(0.45, 0.0, 0.0).unwrap();
        let extrapolator = DifferentialDriveLineFollow::new(1.0, 180_f64.to_radians()).unwrap();
        let env = Arc::new(CcbsEnvironment::new(Arc::new(DynamicEnvironment::new(
            profile,
        ))));
        let sipp = SippSE2::new_sipp_se2(
            graph.clone(),
            graph,
            extrapolator,
            env,
            TravelEffortCost::default(),
        )
        .unwrap();

        let cancel = Cancellation::new();
        let planner =
            Planner::new(AStarConnect(sipp)).with_halting((QueueLengthLimit(None), cancel.clone()));

        let mut search = planner
            .plan(
                StartSE2 {
                    time: TimePoint::zero(),
                    key: 0,
                    orientation: Orientation::from_angle(0.0),
                },
                GoalSE2::new(1),
            )
            .unwrap();

        // Take one search step before cancelling, then cancel and verify solve()
        // aborts cleanly with SearchStatus::Incomplete.
        assert!(matches!(search.step().unwrap(), SearchStatus::Incomplete));
        cancel.cancel();
        assert!(matches!(search.solve().unwrap(), SearchStatus::Incomplete));
    }

    #[test]
    fn test_negotiate_with_options_cancelled_early() {
        let mut agents = std::collections::BTreeMap::new();
        let agent = Agent {
            start: [0, 0],
            yaw: 0.0,
            goal: [1, 0],
            radius: 0.45,
            speed: 1.0,
            spin: 180_f64.to_radians(),
        };
        // Intentionally give both agents identical endpoints: cancellation
        // should short-circuit before endpoint checks and grid setup.
        agents.insert("a".to_string(), agent);
        agents.insert("b".to_string(), agent);

        let scenario = Scenario {
            agents,
            obstacles: Vec::new(),
            occupancy: HashMap::new(),
            cell_size: 1.0,
            camera_bounds: None,
        };

        let cancel = Cancellation::new();
        cancel.cancel();
        let options = NegotiationOptions::default().with_cancellation(cancel);

        let result = negotiate_with_options(&scenario, &options);
        assert!(matches!(result, Err(NegotiationError::Cancelled)));
    }
}
