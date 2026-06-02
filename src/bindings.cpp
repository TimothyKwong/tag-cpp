#include "bindings.hpp"

PyBox2DWorld::PyBox2DWorld(
     float world_width,
     float world_height,
     float min_velocity,
     float max_velocity,
     int num_good_agents,
     int num_bad_agents,
     float agent_width,
     float agent_height,
     bool is_terminal,
     bool is_dynamic,
     bool does_rotate,
     float init_reward,
     VehicleType vehicle_type,
     std::vector<float> initial_velocity_x,
     std::vector<float> initial_velocity_y,
     std::vector<float> initial_orientation,
     int min_obstacles,
     int max_obstacles,
     std::vector<float> good_actions,
     std::vector<float> bad_actions,
     int action_dim,
     float reward_terminal_good,
     float reward_nonterminal_good,
     float reward_terminal_bad,
     float reward_nonterminal_bad,
     std::optional<unsigned int> seed,
     // Raycast parameters
     int num_rays,
     float spread_radians,
     float max_length,
     std::vector<NoiseType> noise,
     float gaussian_mean,
     float standard_deviation,
     float dropout,
     float quantization,
     float bias
) {
     int total_agents = num_good_agents + num_bad_agents;

     assert(total_agents >= initial_velocity_x.size());
     assert(total_agents >= initial_velocity_y.size());
     assert(total_agents >= initial_orientation.size());
     assert(agent_width == agent_height && "Enforcing square agents for now");
     assert(!good_actions.empty());
     assert(!bad_actions.empty());
     assert(action_dim > 0);
     assert(max_length > 0.0f && "Raycast max length must be positive");
     assert(max_length <= world_width && max_length <= world_height && "Raycast max length must be within world bounds");

     // Random Engine
     RandomEngine random_engine(seed);

     // World configuration
     float origin_x = 0.0f;
     float origin_y = 0.0f;
     WorldConfig world_cfg(
          origin_x,
          origin_y,
          world_width,
          world_height,
          min_velocity,
          max_velocity
     );

     // Map configuration
     float cell_size = agent_width;
     float safety_margin = 1.0f;
     MapConfig map_cfg = {
          origin_x,
          origin_y,
          world_width,
          world_height,
          agent_width,
          agent_height,
          min_obstacles,
          max_obstacles,
          cell_size,
          safety_margin,
          random_engine
     };

     RewardConfig reward_cfg = {
        {reward_terminal_good, reward_nonterminal_good},
        {reward_terminal_bad, reward_nonterminal_bad}
     };

     std::unordered_map<AgentType, ActionConfig> action_cfg = {
        { AgentType::GOOD, ActionConfig::Discrete(good_actions, action_dim) },
        { AgentType::BAD,  ActionConfig::Discrete(bad_actions,action_dim) }
     };

     // Raycast setup
     RaycastParams ray_params(
          num_rays,
          spread_radians,
          max_length
     );

     SensorNoiseConfig noise_params(
          noise,
          gaussian_mean,
          standard_deviation,
          dropout,
          quantization,
          bias
     );

     auto noise_model = std::make_shared<SensorNoiseModel>(
          noise_params
     );

     int cells_per_axis = 2 * static_cast<int>(max_length);
     AgentConfig agent_cfg = {
          num_good_agents,
          num_bad_agents,
          agent_width,
          agent_height,
          is_terminal,
          is_dynamic,
          does_rotate,
          vehicle_type,
          min_velocity,
          max_velocity,
          initial_velocity_x,
          initial_velocity_y,
          initial_orientation,
          init_reward,
          reward_cfg,
          random_engine,
          ray_params,
          noise_model,
          cell_size,
          cells_per_axis
     };

     world = std::make_unique<Box2DWorld>(
          world_cfg,
          map_cfg,
          agent_cfg,
          action_cfg
     );
}

void PyBox2DWorld::step_environment(const std::unordered_map<int, AgentTwist>& discreteActions, float dt)
{
     world->step_environment(discreteActions, dt);
}

void PyBox2DWorld::reset(bool reset_agents, bool reset_map)
{
     world->reset(reset_agents, reset_map);
}

int PyBox2DWorld::get_transition_dim() const
{
     return world->get_transition_dim();
}

std::unordered_map<int, AgentTransition> PyBox2DWorld::get_mdp_transition() const
{
     return world->get_mdp_transition();
}

std::unordered_map<int, std::vector<AgentTransition>> PyBox2DWorld::get_visible_transition() const
{
     return world->get_visible_transition();
}

std::unordered_map<int, std::vector<int>> PyBox2DWorld::get_occupancy_maps() const
{
    std::unordered_map<int, std::vector<int>> occupancy_maps;

     for (auto& [id, agent] : world->get_agents()) 
     {
          const auto& grid = agent.occupancy->GetGrid().occupancy;
          std::vector<int> occupancy(grid.size());

          std::transform(
               grid.begin(), grid.end(), occupancy.begin(),
               [](auto c){ return static_cast<int>(c.type); }
          );

          occupancy_maps[id] = occupancy;
     }

     return occupancy_maps;
}

std::unordered_map<int, AgentEntity>& PyBox2DWorld::get_agents()
{
    return world->get_agents();
}

std::unordered_map<int, AgentEntity*> PyBox2DWorld::get_agents(AgentType type)
{
     std::unordered_map<int, AgentEntity*> agent_map;

     for (auto& [id, agent] : world->get_agents()) 
     {
          if (agent.config.type == type) 
          {
               agent_map[id] = &agent;
          }
     }

     return agent_map;
}

std::unordered_map<int, std::vector<std::vector<float>>>
PyBox2DWorld::get_action_spaces()
{
    std::unordered_map<int, std::vector<std::vector<float>>> action_spaces;

     for (const auto& [id, agent] : world->get_agents()) 
     {
          action_spaces[id] = agent.config.action_space;
     }

    return action_spaces;
}

// TODO: Not properly exposed to Python yet
//       Create agents using same parameters as initialized
//       Have map track agents pose. Add pose to candidate positions. Add agent locations to map.
void PyBox2DWorld::add_agents(const AgentConfig& agent_cfg, const std::unordered_map<AgentType, ActionConfig>& action_cfg)
{
     world->add_agents(agent_cfg, action_cfg);
}

void PyBox2DWorld::remove_agents(std::vector<int> agents) 
{
    world->remove_agents(agents);
}

std::vector<const ObstacleInfo*> PyBox2DWorld::get_obstacles()
{
     return world->get_obstacles();
}

std::unordered_map<int, const std::vector<HitInfo>*> PyBox2DWorld::get_agent_sensor_hits()
{
    return world->get_agent_sensor_hits();
}

const Grid& PyBox2DWorld::get_map()
{
     return world->get_map();
}

void PyBox2DWorld::set_using_state_estimation(bool is_estimate)
{
     world->set_using_state_estimation(is_estimate);
}

PYBIND11_MODULE(libbox2d_sim, m) 
{
     py::enum_<AgentType>(m, "AgentType")
          .value("Good", AgentType::GOOD)
          .value("Bad", AgentType::BAD)
          .export_values();

     py::enum_<ActionType>(m, "ActionType")
          .value("Discrete", ActionType::DISCRETE)
          .value("Continuous", ActionType::CONTINUOUS)
          .export_values();

     py::enum_<VehicleType>(m, "VehicleType")
          .value("Omni", VehicleType::OMNI)
          .export_values()
     ;

     py::enum_<NoiseType>(m, "NoiseType")
          .value("NoNoise", NoiseType::NoNoise)
          .value("Gaussian", NoiseType::Gaussian)
          .value("Dropout", NoiseType::Dropout)
          .value("Quantization", NoiseType::Quantization)
          .value("Bias", NoiseType::Bias)
          .export_values();

     py::enum_<CellType>(m, "CellType")
          .value("Unknown", CellType::Unknown)
          .value("Free", CellType::Free)
          .value("Static", CellType::Static)
          .value("Dynamic", CellType::Dynamic)
          .export_values();

     py::class_<Vec2>(m, "Vec2")
          .def(py::init<float, float>(), py::arg("x"), py::arg("y"))
          .def_readwrite("x", &Vec2::x)
          .def_readwrite("y", &Vec2::y)
     ;

     py::class_<CellState>(m, "CellState")
          .def_readwrite("type", &CellState::type)
          .def("__deepcopy__", [](const CellState &self, py::dict) {
               CellState copy(self);
               return copy;
          })
     ;

     py::class_<AgentTwist>(m, "AgentTwist")
          .def(py::init<float, float, float>(), py::arg("vx"), py::arg("vy"), py::arg("omega"))
          .def_readwrite("vx", &AgentTwist::vx)
          .def_readwrite("vy", &AgentTwist::vy)
          .def_readwrite("omega", &AgentTwist::omega)
     ;

     py::class_<AgentBeliefState>(m, "AgentBeliefState")
          .def(py::init<float, float, float, float, float, float, float, float>(),
               py::arg("position_x") = 0.0f,
               py::arg("position_y") = 0.0f,
               py::arg("velocity_x") = 0.0f,
               py::arg("velocity_y") = 0.0f,
               py::arg("orientation") = 0.0f,
               py::arg("angular_velocity") = 0.0f,
               py::arg("linear_acceleration") = 0.0f,
               py::arg("angular_acceleration") = 0.0f
          )
          .def_readwrite("position", &AgentBeliefState::position)
          .def_readwrite("orientation", &AgentBeliefState::orientation)
          .def_readwrite("velocity", &AgentBeliefState::velocity)
          .def_readwrite("angular_velocity", &AgentBeliefState::angular_velocity)
          .def_readwrite("mu", &AgentBeliefState::mu)
          .def_readwrite("P", &AgentBeliefState::P)
     ;

     py::class_<ActionConfig>(m, "ActionConfig")
          .def(py::init<ActionType, std::vector<float>, size_t>(),
               py::arg("action_type"),
               py::arg("actions"),
               py::arg("action_dim")
          )
     ;

     py::class_<AgentTransition>(m, "Transition")
          .def_readwrite("id", &AgentTransition::id)
          .def_readwrite("px", &AgentTransition::px)
          .def_readwrite("py", &AgentTransition::py)
          .def_readwrite("omega", &AgentTransition::omega)
          .def_readwrite("vx", &AgentTransition::vx)
          .def_readwrite("vy", &AgentTransition::vy)
          .def_readwrite("wz", &AgentTransition::wz)
          .def_readwrite("type", &AgentTransition::type)
          .def_readwrite("reward", &AgentTransition::reward)
          .def_readwrite("is_terminal", &AgentTransition::is_terminal)
          .def_static("kDim", []() { return AgentTransition::kDim; })
          .def("__iter__", [](const AgentTransition &a) {
               auto t = py::make_tuple(
                    a.px, a.py, a.omega, a.vx, a.vy, a.wz, a.type, a.reward, a.is_terminal
               );
               return t.attr("__iter__")();
          })
     ;

     py::class_<RewardConfig>(m, "RewardConfig")
          .def(py::init<float, float>(),
               py::arg("reward_if_terminal") = 0.0f,
               py::arg("reward_if_not_terminal") = 0.0f)
     ;

     py::class_<ObstacleInfo>(m, "ObstacleInfo")
          // .def(py::init<ObstacleShape, int, bool,float, float, float, float, float, bool, bool>())
          .def_readwrite("width", &ObstacleInfo::width)
          .def_readwrite("height", &ObstacleInfo::height)
          .def_readwrite("position_x", &ObstacleInfo::position_x)
          .def_readwrite("position_y", &ObstacleInfo::position_y)
          .def_readwrite("orientation_radians", &ObstacleInfo::orientation_radians)
          .def_readwrite("id", &ObstacleInfo::id)
          .def_readwrite("shape", &ObstacleInfo::shape)
          .def_readwrite("is_dynamic", &ObstacleInfo::is_dynamic)
          .def_readwrite("is_bullet", &ObstacleInfo::is_bullet)
          .def_readwrite("is_awake", &ObstacleInfo::is_awake)
     ;

     py::class_<Grid>(m, "Grid")
          // .def(py::init<int, int, float, float, float, CellState>())
          .def_readwrite("cols", &Grid::cols)
          .def_readwrite("rows", &Grid::rows)
          .def_readwrite("cell_size", &Grid::cell_size)
          .def_readwrite("origin_x", &Grid::origin_x)
          .def_readwrite("origin_y", &Grid::origin_y)
          .def_readwrite("occupancy", &Grid::occupancy)
          .def("view_grid", &Grid::ViewGrid)
     ;

     py::class_<HitInfo>(m, "HitInfo")
          // .def(py::init<Vec2, Vec2, float, CellState>())
          .def_readwrite("point", &HitInfo::point)
          .def_readwrite("normal", &HitInfo::normal)
          .def_readwrite("fraction", &HitInfo::fraction)
          .def_readwrite("state", &HitInfo::state)
     ;

     py::class_<AgentEntity>(m, "AgentEntity")
          .def_static("from_profile_state", [](const AgentProfile& config, const AgentState& state) {
               return AgentEntity(config, state, nullptr, nullptr);
          })
          
          .def_property_readonly("id", [](const AgentEntity& e) { return e.config.id; })
          .def_property_readonly("type", [](const AgentEntity& e) { return e.config.type; })
          .def_property("px",
               [](const AgentEntity& e) { return e.state.gt.position.x; },
               [](AgentEntity& e, float value) { 
                    auto pos = e.physics.body->GetPosition();
                    auto angle = e.physics.body->GetAngle();
                    e.state.gt.position.x = value;
                    e.physics.body->SetTransform(b2Vec2(value, pos.y), angle);
               }
          )
          .def_property("py",
               [](const AgentEntity& e) { return e.state.gt.position.y; },
               [](AgentEntity& e, float value) {
                    auto pos = e.physics.body->GetPosition();
                    auto angle = e.physics.body->GetAngle();
                    e.state.gt.position.y = value;
                    e.physics.body->SetTransform(b2Vec2(pos.x, value), angle);
               }
          )
          .def_property_readonly("vx", [](const AgentEntity& e) { return e.state.gt.velocity.x; })
          .def_property_readonly("vy", [](const AgentEntity& e) { return e.state.gt.velocity.y; })
          .def_property_readonly("wz", [](const AgentEntity& e) { return e.state.gt.angular_velocity.z; })
          .def_property_readonly("orientation", [](const AgentEntity& e) { return e.state.gt.orientation; })
          .def_property_readonly("reward", [](const AgentEntity& e) { return e.state.reward; })
          .def_property_readonly("is_terminal", [](const AgentEntity& e) { return e.state.is_terminal; })
          .def_property_readonly("collision_overlap", [](const AgentEntity& e) { return e.metadata->overlaps; })
          
          .def_property("px_belief", 
               [](const AgentEntity& e) { return e.state.belief.front()->position.x; },
               [](AgentEntity& e, float value) { e.state.belief.front()->position.x = value; }
          )
          .def_property("py_belief", 
               [](const AgentEntity& e) { return e.state.belief.front()->position.y; },
               [](AgentEntity& e, float value) { e.state.belief.front()->position.y = value; }
          )
          .def_property_readonly("orientation_belief", [](const AgentEntity& e) { return e.state.belief.front()->orientation; })
          .def_property_readonly("vx_belief", [](const AgentEntity& e) { return e.state.belief.front()->velocity.x; })
          .def_property_readonly("vy_belief", [](const AgentEntity& e) { return e.state.belief.front()->velocity.y; })
          .def_property_readonly("wz_belief", [](const AgentEntity& e) { return e.state.belief.front()->angular_velocity.z; })
          .def_property_readonly("mux_belief", [](const AgentEntity& e) { return e.state.belief.front()->mu.x; })
          .def_property_readonly("muy_belief", [](const AgentEntity& e) { return e.state.belief.front()->mu.y; })
          .def_property_readonly("covariance_belief", [](const AgentEntity& e) {
               const auto& P = e.state.belief.front()->P;
               return py::array_t<float>(
                    {3, 3},
                    {sizeof(float)*3, sizeof(float)},
                    &P.m[0][0]
               );
          })
          .def_property_readonly("occupancy_map", [](const AgentEntity& e) -> const Grid& {
               if (!e.occupancy) { throw std::runtime_error("Agent occupancy map deinitialized."); }
               return e.occupancy->GetGrid();
          })
     ;

     py::class_<PyBox2DWorld>(m, "PyBox2DWorld")
          .def(py::init<
                    float, 
                    float,
                    float, 
                    float,
                    int, 
                    int,
                    float, 
                    float,
                    bool, 
                    bool,
                    bool,
                    float,
                    VehicleType,
                    std::vector<float>, 
                    std::vector<float>,
                    std::vector<float>,
                    int, 
                    int,
                    std::vector<float>, 
                    std::vector<float>,
                    int,
                    float, 
                    float, 
                    float, 
                    float,
                    std::optional<unsigned int>,
                    int, 
                    float, 
                    float,
                    std::vector<NoiseType>,
                    float, 
                    float, 
                    float, 
                    float, 
                    float
               >(),
               py::arg("world_width"),
               py::arg("world_height"),
               py::arg("min_velocity"),
               py::arg("max_velocity"),
               py::arg("num_good_agents"),
               py::arg("num_bad_agents"),
               py::arg("agent_width"),
               py::arg("agent_height"),
               py::arg("is_terminal"),
               py::arg("is_dynamic"),
               py::arg("does_rotate"),
               py::arg("init_reward"),
               py::arg("kinematics_type"),
               py::arg("initial_velocity_x"),
               py::arg("initial_velocity_y"),
               py::arg("orientation"),
               py::arg("min_obstacles"),
               py::arg("max_obstacles"),
               py::arg("good_actions"),
               py::arg("bad_actions"),
               py::arg("action_dim"),
               py::arg("reward_terminal_good")    = -100.0f,
               py::arg("reward_nonterminal_good") = 1.0f,
               py::arg("reward_terminal_bad")     = 100.0f,
               py::arg("reward_nonterminal_bad")  = -1.0f,
               py::arg("seed")                    = std::nullopt,
               py::arg("num_rays")                = 32,
               py::arg("spread_radians")          = 2 * M_PI,
               py::arg("max_length")              = 18.0f,
               py::arg("noise")                   = std::vector<NoiseType>{NoiseType::Gaussian},
               py::arg("gaussian_mean")           = 0.0f,
               py::arg("standard_deviation")      = 0.1f,
               py::arg("dropout")                 = 0.1f,
               py::arg("quantization")            = 0.01f,
               py::arg("bias")                    = 0.0f
          )
          .def("step_environment", &PyBox2DWorld::step_environment, py::arg("discreteActions"), py::arg("dt") = 1.0f / 60.0f)
          .def("reset", &PyBox2DWorld::reset, py::arg("reset_agents") = true, py::arg("reset_map") = true)
          .def("get_transition_dim", &PyBox2DWorld::get_transition_dim)
          .def("get_mdp_transition", &PyBox2DWorld::get_mdp_transition)
          .def("get_visible_transition", &PyBox2DWorld::get_visible_transition)
          .def("get_agents", py::overload_cast<>(&PyBox2DWorld::get_agents), py::return_value_policy::reference_internal)
          .def("get_agents", py::overload_cast<AgentType>(&PyBox2DWorld::get_agents), py::arg("type"), py::return_value_policy::reference_internal)
          .def("add_agents", &PyBox2DWorld::add_agents)
          .def("remove_agents", &PyBox2DWorld::remove_agents)
          .def("get_map", &PyBox2DWorld::get_map)
          .def("get_obstacles", &PyBox2DWorld::get_obstacles, py::return_value_policy::reference_internal)
          .def("get_agent_sensor_hits", &PyBox2DWorld::get_agent_sensor_hits)
          .def("set_using_state_estimation", &PyBox2DWorld::set_using_state_estimation, py::arg("is_estimate"))
          .def("get_action_spaces", &PyBox2DWorld::get_action_spaces)
          .def("get_occupancy_maps", &PyBox2DWorld::get_occupancy_maps)
     ;
}