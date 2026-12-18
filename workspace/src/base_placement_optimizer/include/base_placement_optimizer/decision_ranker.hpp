#pragma once

#include <cmath>
#include <fstream>
#include <nlohmann/json.hpp>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

namespace mie1075
{
class DecisionRanker
{
public:
  DecisionRanker(
    const std::string & path, const std::string & schema,
    const std::vector<std::string> & fields)
  {
    std::ifstream input(path);
    if (!input) {
      throw std::runtime_error("Could not open ranking checkpoint");
    }
    input >> spec_;
    if (spec_.at("schema") != schema || spec_.at("ordered_features") != fields) {
      throw std::runtime_error("Ranking checkpoint schema mismatch");
    }
    fields_ = fields.size();
    algorithm_ = spec_.at("algorithm").get<std::string>();
    if (algorithm_ == "logistic_linear_score") {
      for (const auto &pair : spec_.value("feature_products", nlohmann::json::array())) {
        if (pair.size() != 2 || pair.at(0).get<size_t>() >= fields_ || pair.at(1).get<size_t>() >= fields_) {
          throw std::runtime_error("Invalid ranker feature product");
        }
        products_.emplace_back(pair.at(0).get<size_t>(),pair.at(1).get<size_t>());
      }
      mean_ = read_vector("mean");
      scale_ = read_vector("scale");
      coefficients_ = read_vector("coefficients");
      intercept_ = spec_.at("intercept").get<double>();
      for (const double scale : scale_) {
        if (scale <= 0.) {
          throw std::runtime_error("Nonpositive preprocessing scale");
        }
      }
    } else if (algorithm_ != "random_forest" || spec_.at("trees").empty()) {
      throw std::runtime_error("Unsupported or empty ranking checkpoint");
    }
  }

  double score(const std::vector<double> & values) const
  {
    if (values.size() != fields_) {
      throw std::runtime_error("Unexpected feature dimensions");
    }
    for (const double value : values) {
      if (!std::isfinite(value)) {
        throw std::runtime_error("Non-finite ranking feature");
      }
    }

    if (algorithm_ == "logistic_linear_score") {
      double result = intercept_;
      for (size_t i = 0; i < fields_; ++i) {
        result += coefficients_[i] * (values[i] - mean_[i]) / scale_[i];
      }
      for (size_t j = 0; j < products_.size(); ++j) {
        const auto [a,b] = products_[j];
        const size_t i=fields_+j;
        result += coefficients_[i] * (values[a]*values[b] - mean_[i]) / scale_[i];
      }
      return finite_score(result);
    }

    double sum = 0.;
    const auto & trees = spec_.at("trees");
    for (const auto & tree : trees) {
      const auto & left = tree.at("left");
      const auto & right = tree.at("right");
      size_t node = 0;
      for (size_t depth = 0; depth < left.size(); ++depth) {
        if (left.at(node).get<int>() < 0) {
          sum += tree.at("positive_fraction").at(node).get<double>();
          break;
        }
        const auto feature = tree.at("feature").at(node).get<size_t>();
        const double threshold = tree.at("threshold").at(node).get<double>();
        const auto & branch = static_cast<float>(values.at(feature)) <= threshold ? left : right;
        const auto successor = branch.at(node).get<size_t>();
        if (successor <= node) {
          throw std::runtime_error("Invalid tree traversal in ranking checkpoint");
        }
        node = successor;
      }
    }
    return finite_score(sum / trees.size());
  }

private:
  static double finite_score(double value)
  {
    if (!std::isfinite(value)) {
      throw std::runtime_error("Non-finite ranking score");
    }
    return value;
  }

  std::vector<double> read_vector(const std::string & name) const
  {
    auto values = spec_.at(name).get<std::vector<double>>();
    if (values.size() != fields_+products_.size()) {
      throw std::runtime_error("Malformed feature preprocessing vector");
    }
    for (double value : values) {
      finite_score(value);
    }
    return values;
  }

  nlohmann::json spec_;
  size_t fields_ = 0;
  std::string algorithm_;
  std::vector<std::pair<size_t,size_t>> products_;
  std::vector<double> mean_, scale_, coefficients_;
  double intercept_ = 0.;
};
}  // namespace mie1075
