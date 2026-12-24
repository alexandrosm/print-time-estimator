// The input shaper as the printer comes from the factory.
#pragma once
#include "src/feature/input_shaper/input_shaper_config.hpp"
inline struct Store {
  input_shaper::Config get_input_shaper_config() { return {{input_shaper::axis_defaults[0], input_shaper::axis_defaults[1], std::nullopt}, std::nullopt}; }
} store;
inline Store &config_store() { return store; }
