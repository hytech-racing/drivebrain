#include "SlamFrontend.hpp"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <limits>
#include <tuple>
#include <unordered_set>
#include <utility>
#include <vector>
#include <gtsam/geometry/Pose2.h>
#include <Geometry.hpp>
#include <FoxgloveServer.hpp>
#include <spdlog/spdlog.h>

namespace slam {

namespace {

struct Pair {
    double distance;
    std::size_t detection;
    std::size_t target;
};

/**
 * Greedy one-to-one matching of unused detections to targets: closest pair first, each side matched at most once
 *
 * @param distance distance(d, t) between detection d (row) and target t (column), compared against the gate
 * @return the (detection, target) pairs matched; matched detections are marked used
 */
std::vector<std::pair<std::size_t, std::size_t>> nearest_neighbor(const Eigen::MatrixXd& distance,
                                                                         std::vector<bool>& used, const double gate) {
    std::vector<Pair> pairs;
    for (std::size_t d = 0; d < static_cast<std::size_t>(distance.rows()); ++d) {
        if (used[d]) continue; // this detection was matched in an earlier stage, skip
        for (std::size_t t = 0; t < static_cast<std::size_t>(distance.cols()); ++t) {
            if (distance(d, t) <= gate) {
                pairs.push_back({distance(d, t), d, t});
            }
        }
    }

    std::sort(pairs.begin(), pairs.end(), [](const Pair& a, const Pair& b) {
        return std::tie(a.distance, a.detection, a.target) < std::tie(b.distance, b.detection, b.target);
    });

    std::vector<bool> target_used(distance.cols(), false);
    std::vector<std::pair<std::size_t, std::size_t>> matches;
    for (const Pair& pair : pairs) {
        if (used[pair.detection] || target_used[pair.target]) {
            continue;
        }
        used[pair.detection] = true;
        target_used[pair.target] = true;
        matches.emplace_back(pair.detection, pair.target);
    }
    return matches;
}

// A candidate unseen for this long is dropped
constexpr std::uint64_t UNCONFIRMED_MAX_AGE_NS = 3'000'000'000;
constexpr std::uint64_t IN_GRAPH_MAX_AGE_NS = 1'000'000'000;

}  // namespace

SlamFrontend::SlamFrontend() {
    _candidate_gate_m = core::FoxgloveServer::instance().get_param<float>("Slam/candidate_gate_m").value();
    _minimum_evidence_to_confirm =
        core::FoxgloveServer::instance().get_param<float>("Slam/minimum_evidence_to_confirm").value();
    _minimum_evidence_baseline_m =
        core::FoxgloveServer::instance().get_param<float>("Slam/minimum_evidence_baseline_m").value();
    _minimum_detection_confidence =
        core::FoxgloveServer::instance().get_param<float>("Slam/minimum_detection_confidence").value();
}

std::optional<ObservationFrame> SlamFrontend::process_frame(const ConeFrame& frame) {
    _debug.Clear();
    _debug.set_timestamp_ns(frame.timestamp_ns);
    dv_msgs::SlamFrontendDiagnostics& diag = *_debug.mutable_diagnostics();
    diag.set_detections_received(frame.detections.size());
    if ((_last_frame_ns && frame.timestamp_ns <= *_last_frame_ns) ||
        !frame.pose_odom_from_base.matrix().allFinite()) {
        return std::nullopt;
    }

    if (!_last_frame_ns) {
        _odom_data.start_odom_pose = frame.pose_odom_from_base;
    } else {
        _odom_data.pose_start_from_base = _odom_data.start_odom_pose.inverse() * frame.pose_odom_from_base;
        _odom_data.distance_traveled += (frame.pose_odom_from_base.translation() - _odom_data.prev_odom_pose.translation()).norm();
    }
    _odom_data.prev_odom_pose = frame.pose_odom_from_base;

    _last_frame_ns = frame.timestamp_ns;

    // A little past the detection range, so we're ready before the start cones come into view
    const double approach_radius_m = ACTIVE_LANDMARK_DISTANCE_M + 5.0;
    const bool near_start = _odom_data.pose_start_from_base.translation().norm() < approach_radius_m;
    if (!near_start) {
        _left_start = true;
    }
    if (_mode != SlamMode::Localization) {
        _mode = near_start && _left_start ? SlamMode::ClosingLap : SlamMode::Mapping;
    }

    std::vector<Detection> detections;
    for (const ConeDetection& detection : frame.detections) {
        if (detection.position_base_m.allFinite() && std::isfinite(detection.confidence) &&
            detection.confidence <= 1.0 &&
            detection.confidence >= _minimum_detection_confidence) {
            detections.push_back({detection.position_base_m,
                                  frame.pose_odom_from_base * detection.position_base_m,
                                  detection.confidence, detection.color, detection.color_confidence});
        } else {
            diag.set_detections_rejected_invalid(diag.detections_rejected_invalid() + 1);
        }
    }
    _debug.set_frame_accepted(true);
    std::vector<bool> used(detections.size(), false);

    ObservationFrame out{frame.timestamp_ns, frame.pose_odom_from_base, {}};

    if (_mode == SlamMode::Localization) {
        _localize(detections, out);
        _debug.set_landmark_observations(out.observations.size());
        return out;
    }

    // Most trusted first; a detection is matched at most once
    if (_mode == SlamMode::ClosingLap) {
        _try_close_lap(detections, used, out);
    }
    _match_mapped_landmarks(detections, used, out);
    _match_graph_landmarks(detections, used, out);
    _match_unconfirmed(detections, used, out); // increase cone evidence
    _spawn_candidates(detections, used, out);
    _prune_candidates(out.timestamp_ns);

    _debug.set_landmark_observations(out.observations.size());
    for (const LandmarkObservation& observation : out.observations) {
        _last_observed_distance_m[observation.landmark_id] = _odom_data.distance_traveled;
        if (observation.status == LandmarkStatus::New) {
            if (_odom_data.distance_traveled <= approach_radius_m) {
                _start_ids.emplace(observation.landmark_id);
            }
            _debug.add_new_landmark_ids(observation.landmark_id);
        }
    }

    return out;
}

bool SlamFrontend::set_map(const MapState& state, const bool freeze) {
    if (!state.pose_map_from_odom.matrix().allFinite() ||
        (_map_state && (state.timestamp_ns <= _map_state->timestamp_ns ||
                        state.sequence <= _map_state->sequence))) {
        return false;
    }

    std::unordered_set<std::uint64_t> map_ids;
    for (const MapLandmark& landmark : state.landmarks) {
        if (!landmark.position_map_m.allFinite() ||
            landmark.landmark_id == std::numeric_limits<std::uint64_t>::max() ||
            !map_ids.insert(landmark.landmark_id).second) {
            return false;
        }
    }

    for (const std::uint64_t id : map_ids) {
        _next_landmark_id = std::max(_next_landmark_id, id + 1);
    }

    _candidates.erase(std::remove_if(_candidates.begin(), _candidates.end(),
                                     [&](const Candidate& candidate) {
                                         return candidate.landmark_id && map_ids.count(*candidate.landmark_id);
                                     }),
                      _candidates.end());

    _map_state = state;
    if (freeze) {
        _candidates.clear();
        _mode = SlamMode::Localization;
        spdlog::info("SLAM: lap closed, localizing against {} landmarks", state.landmarks.size());
    }
    return true;
}

std::shared_ptr<dv_msgs::Cones> SlamFrontend::cone_map(const std::uint64_t timestamp_ns) const {
    if (!_map_state) {
        return nullptr;
    }

    auto map = std::make_shared<dv_msgs::Cones>();
    map->set_timestamp_us(timestamp_ns / 1000);

    const auto add = [&](std::uint64_t id, const Eigen::Vector2d& position_map_m, bool optimized) {
        dv_msgs::Cones::Cone* cone = map->add_cones();
        cone->mutable_position()->set_x(static_cast<float>(position_map_m.x()));
        cone->mutable_position()->set_y(static_cast<float>(position_map_m.y()));
        cone->set_landmark_id(id);
        cone->set_optimized(optimized);
        const auto it = _color_by_landmark_id.find(id);
        if (it != _color_by_landmark_id.end()) {
            const auto [color, confidence] = it->second.estimate();
            cone->set_color(color);
            cone->set_color_confidence(static_cast<float>(confidence));
        }
    };

    for (const MapLandmark& landmark : _map_state->landmarks) {
        add(landmark.landmark_id, landmark.position_map_m, true);
    }
    for (const Candidate& candidate : _candidates) {
        if (candidate.landmark_id) {
            add(*candidate.landmark_id, _map_state->pose_map_from_odom * candidate.position_odom_m, false);
        }
    }

    std::sort(map->mutable_cones()->begin(), map->mutable_cones()->end(),
              [](const dv_msgs::Cones::Cone& a, const dv_msgs::Cones::Cone& b) {
                  return a.landmark_id() < b.landmark_id();
              });
    return map;
}

SlamFrontend::Matches SlamFrontend::_associate(const std::vector<Detection>& detections,
                                               const std::vector<MapLandmark>& landmarks, std::vector<bool>& used,
                                               const Eigen::Isometry2d& map_from_base, const double gate) const {
    Eigen::MatrixXd distance(detections.size(), landmarks.size());
    for (std::size_t d = 0; d < detections.size(); ++d) {
        const Eigen::Vector2d detection_map_m = map_from_base * detections[d].position_base_m;
        for (std::size_t l = 0; l < landmarks.size(); ++l) {
            distance(d, l) = (detection_map_m - landmarks[l].position_map_m).norm();
        }
    }
    return nearest_neighbor(distance, used, gate);
}

std::optional<Eigen::Isometry2d> SlamFrontend::_fit_pose(const std::vector<Detection>& detections,
                                                         const std::vector<MapLandmark>& landmarks,
                                                         const Matches& matches) const {
    if (matches.size() < MIN_FIT_MATCHES) {
        return std::nullopt;
    }

    gtsam::Point2Pairs map_base_pairs;
    for (const auto& [d, l] : matches) {
        map_base_pairs.emplace_back(landmarks[l].position_map_m, detections[d].position_base_m);
    }
    const auto aligned = gtsam::Pose2::Align(map_base_pairs);
    if (!aligned) {
        return std::nullopt;
    }
    const Eigen::Isometry2d map_from_base = core::geometry::make_pose2d(aligned->x(), aligned->y(), aligned->theta());

    double squared_error = 0.0;
    for (const auto& [map_point, base_point] : map_base_pairs) {
        squared_error += (map_from_base * base_point - map_point).squaredNorm();
    }
    const double rmse = std::sqrt(squared_error / static_cast<double>(matches.size()));
    if (rmse > MAX_FIT_RMSE_M) {
        return std::nullopt;
    }
    return map_from_base;
}

void SlamFrontend::_observe_landmarks(const std::vector<Detection>& detections,
                                      const std::vector<MapLandmark>& landmarks, const Matches& matches,
                                      ObservationFrame& out) {
    dv_msgs::SlamFrontendDiagnostics& diag = *_debug.mutable_diagnostics();
    for (const auto& [d, l] : matches) {
        const std::uint64_t id = landmarks[l].landmark_id;
        out.observations.push_back({id, detections[d].position_base_m, LandmarkStatus::InMap});
        _color_by_landmark_id[id].add(detections[d].color, detections[d].color_confidence);
        diag.set_optimized_associations(diag.optimized_associations() + 1);
    }
}

void SlamFrontend::_try_close_lap(const std::vector<Detection>& detections, std::vector<bool>& used,
                                  ObservationFrame& out) {
    if (!_map_state) {
        return;
    }
    std::vector<MapLandmark> start_landmarks;
    for (const MapLandmark& landmark : _map_state->landmarks) {
        if (_start_ids.count(landmark.landmark_id)) {
            start_landmarks.push_back(landmark);
        }
    }

    const Eigen::Isometry2d& predicted = _odom_data.pose_start_from_base;
    const Matches matches = _associate(detections, start_landmarks, used, predicted, START_ASSOCIATION_GATE_M);

    const std::optional<Eigen::Isometry2d> fit = _fit_pose(detections, start_landmarks, matches);
    ++_good_fits;
    if (!fit || predicted.translation().norm() > START_RADIUS_M ||
        std::abs(core::geometry::yaw(predicted)) > START_MAX_HEADING_DIFF_RAD) {
        _good_fits = 0;
        return;
    }
    if (_good_fits < CLOSURE_SCANS) {
        return;
    }

    _observe_landmarks(detections, start_landmarks, matches, out);
    out.closes_lap = true;
    spdlog::info("SLAM: closing lap with {} cones, odometry off by {:.2f} m", matches.size(),
                 (fit->translation() - predicted.translation()).norm());
}

void SlamFrontend::_localize(const std::vector<Detection>& detections, ObservationFrame& out) {
    const Eigen::Isometry2d predicted = _map_state->pose_map_from_odom * out.pose_odom_from_base;
    std::vector<bool> used(detections.size(), false);
    const Matches matches = _associate(detections, _map_state->landmarks, used, predicted, _candidate_gate_m);
    const std::optional<Eigen::Isometry2d> fit = _fit_pose(detections, _map_state->landmarks, matches);
    if (!fit) {
        return;
    }
    _observe_landmarks(detections, _map_state->landmarks, matches, out);

    const Eigen::Isometry2d error = predicted.inverse() * *fit;
    const Eigen::Isometry2d step = core::geometry::make_pose2d(LOCALIZATION_GAIN * error.translation().x(),
                                                               LOCALIZATION_GAIN * error.translation().y(),
                                                               LOCALIZATION_GAIN * core::geometry::yaw(error));
    _map_state->pose_map_from_odom = predicted * step * out.pose_odom_from_base.inverse();
}

void SlamFrontend::_match_mapped_landmarks(const std::vector<Detection>& detections, std::vector<bool>& used,
                                           ObservationFrame& out) {
    if (!_map_state || _map_state->timestamp_ns > out.timestamp_ns) {
        return;
    }
    std::vector<MapLandmark> landmarks;
    for (const MapLandmark& landmark : _map_state->landmarks) {
        // Start cones we haven't seen in a while are left for _try_close_lap
        const bool is_start = _start_ids.count(landmark.landmark_id) > 0;
        const double since_seen_m = _odom_data.distance_traveled - _last_observed_distance_m[landmark.landmark_id];
        if (!is_start || since_seen_m <= ACTIVE_LANDMARK_DISTANCE_M) {
            landmarks.push_back(landmark);
        }
    }

    const Eigen::Isometry2d map_from_base = _map_state->pose_map_from_odom * out.pose_odom_from_base;
    const Matches matches = _associate(detections, landmarks, used, map_from_base, _candidate_gate_m);
    _observe_landmarks(detections, landmarks, matches, out);
}

void SlamFrontend::_match_graph_landmarks(const std::vector<Detection>& detections, std::vector<bool>& used,
                                          ObservationFrame& out) {
    dv_msgs::SlamFrontendDiagnostics& diag = *_debug.mutable_diagnostics();
    for (const auto& [d, c] : _match_candidates(CandidateState::InGraph, detections, used, out.timestamp_ns)) {
        const Detection& detection = detections[d];
        const std::uint64_t id = *_candidates[c].landmark_id;
        _color_by_landmark_id[id].add(detection.color, detection.color_confidence);
        out.observations.push_back({id, detection.position_base_m, LandmarkStatus::InGraph});
        diag.set_pending_associations(diag.pending_associations() + 1);
    }
}

void SlamFrontend::_match_unconfirmed(const std::vector<Detection>& detections, std::vector<bool>& used,
                                      ObservationFrame& out) {
    dv_msgs::SlamFrontendDiagnostics& diag = *_debug.mutable_diagnostics();
    const Eigen::Vector2d car_odom_m = out.pose_odom_from_base.translation();
    for (const auto& [d, c] : _match_candidates(CandidateState::Unconfirmed, detections, used, out.timestamp_ns)) {
        const Detection& detection = detections[d];
        Candidate& candidate = _candidates[c];
        diag.set_tentative_associations(diag.tentative_associations() + 1);
        candidate.color_evidence.add(detection.color, detection.color_confidence);

        // evidence only counts from a new vantage point
        if ((car_odom_m - candidate.evidence_position_odom_m).norm() >= _minimum_evidence_baseline_m) {
            candidate.evidence += detection.confidence;
            candidate.evidence_position_odom_m = car_odom_m;
        }
        if (candidate.evidence >= _minimum_evidence_to_confirm) {
            diag.set_tracks_promoted(diag.tracks_promoted() + 1);
            candidate.landmark_id = _next_landmark_id++;
            _color_by_landmark_id[*candidate.landmark_id] = candidate.color_evidence;
            out.observations.push_back({*candidate.landmark_id, detection.position_base_m, LandmarkStatus::New});
        }
    }
}

std::vector<std::pair<std::size_t, std::size_t>> SlamFrontend::_match_candidates(
    const CandidateState state, const std::vector<Detection>& detections, std::vector<bool>& used,
    const std::uint64_t now_ns) {
    std::vector<std::size_t> candidate_indices;
    for (std::size_t i = 0; i < _candidates.size(); ++i) {
        if (_candidates[i].state() == state) candidate_indices.push_back(i);
    }

    Eigen::MatrixXd distance(detections.size(), candidate_indices.size());
    for (std::size_t d = 0; d < detections.size(); ++d) {
        for (std::size_t t = 0; t < candidate_indices.size(); ++t) {
            distance(d, t) = (detections[d].position_odom_m - _candidates[candidate_indices[t]].position_odom_m).norm();
        }
    }

    std::vector<std::pair<std::size_t, std::size_t>> matches;
    for (const auto& [d, t] : nearest_neighbor(distance, used, _candidate_gate_m)) {
        Candidate& candidate = _candidates[candidate_indices[t]];
        const double n = static_cast<double>(candidate.observation_count);
        candidate.position_odom_m = (n * candidate.position_odom_m + detections[d].position_odom_m) / (n + 1.0);
        candidate.observation_count++;
        candidate.last_seen_ns = now_ns;
        matches.emplace_back(d, candidate_indices[t]);
    }
    return matches;
}

void SlamFrontend::_spawn_candidates(const std::vector<Detection>& detections, const std::vector<bool>& used,
                                     const ObservationFrame& out) {
    dv_msgs::SlamFrontendDiagnostics& diag = *_debug.mutable_diagnostics();
    for (std::size_t d = 0; d < detections.size(); ++d) {
        if (used[d]) continue;
        Candidate candidate{std::nullopt, detections[d].position_odom_m, 1, detections[d].confidence,
                            out.pose_odom_from_base.translation(), out.timestamp_ns, {}};
        candidate.color_evidence.add(detections[d].color, detections[d].color_confidence);
        _candidates.push_back(candidate);
        diag.set_tentative_tracks_created(diag.tentative_tracks_created() + 1);
    }
}

void SlamFrontend::_prune_candidates(const std::uint64_t now_ns) {
    const std::size_t before = _candidates.size();
    _candidates.erase(std::remove_if(_candidates.begin(), _candidates.end(),
                                     [&](const Candidate& candidate) {
                                         const std::uint64_t max_age_ns = candidate.state() == CandidateState::InGraph
                                                                              ? IN_GRAPH_MAX_AGE_NS
                                                                              : UNCONFIRMED_MAX_AGE_NS;
                                         return now_ns - candidate.last_seen_ns > max_age_ns;
                                     }),
                      _candidates.end());
    _debug.mutable_diagnostics()->set_tracks_removed_stale(before - _candidates.size());
}

void SlamFrontend::ColorEvidence::add(const dv_msgs::Cones::ConeColor color, const double confidence) {
    if (!std::isfinite(confidence) || confidence <= 0.0) {
        return;
    }
    switch (color) {
        case dv_msgs::Cones::BLUE: blue += confidence; break;
        case dv_msgs::Cones::YELLOW: yellow += confidence; break;
        case dv_msgs::Cones::ORANGE_SMALL: orange_small += confidence; break;
        case dv_msgs::Cones::ORANGE_BIG: orange_big += confidence; break;
        default: break;
    }
}

std::pair<dv_msgs::Cones::ConeColor, double> SlamFrontend::ColorEvidence::estimate() const {
    const double total = blue + yellow + orange_small + orange_big;
    if (!std::isfinite(total) || total <= 0.0) {
        return {dv_msgs::Cones::UNKNOWN, 0.0};
    }

    std::pair<dv_msgs::Cones::ConeColor, double> best{dv_msgs::Cones::BLUE, blue};
    for (const std::pair<dv_msgs::Cones::ConeColor, double>& candidate :
         {std::pair{dv_msgs::Cones::YELLOW, yellow}, std::pair{dv_msgs::Cones::ORANGE_SMALL, orange_small},
          std::pair{dv_msgs::Cones::ORANGE_BIG, orange_big}}) {
        if (candidate.second > best.second) {
            best = candidate;
        }
    }
    return {best.first, best.second / total};
}

}  // namespace slam
