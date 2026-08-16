#pragma once

#include <string>

#include <opencv2/opencv.hpp>

#include "letbe/runtime_config.h"
#include "letbe/strategy.h"
#include "letbe/target.h"
#include "letbe/tray_grid_mvp.h"
#include "letbe/types.h"

namespace letbe {

VisionGateSummary EvaluateVisionExecutionGate(
    const std::map<PieceColor, std::vector<Target>>& targets_by_color,
    int expected_targets,
    bool refinement_enabled);

// Resolve one strategy-board placement into robot XY. Static and visual tray
// modes are deliberately mutually exclusive: visual mode never falls back to
// calibration/place_transform when the tray grid is unavailable.
bool ResolvePlaceRobotPoint(
    const AppConfig& config,
    const calibration::TrayGridResult* tray,
    const cv::Point2d& place_board,
    cv::Point2d* place_mm,
    cv::Point2d* tray_pixel,
    std::string* error);

// VisionPipeline owns the full "image -> targets -> placements -> robot commands"
// chain, but still stays ROS-free.
//
// That is a deliberate architecture choice:
// - ROS nodes should glue modules together
// - pipeline classes should stay testable and readable as plain C++
//
// The most important runtime rule enforced here is:
// "only when 35 pieces are detected can the planner proceed".
class VisionPipeline {
 public:
  explicit VisionPipeline(const AppConfig& config);

  bool Initialize(std::string* error);
  bool Process(const cv::Mat& frame, VisionResult* result, std::string* error) const;
  bool ProcessDetectionsOnly(const cv::Mat& frame,
                             VisionResult* result,
                             std::string* error) const;
  bool CompleteRequiredPlanning(VisionResult* result, std::string* error) const;
  bool ProcessAdvanced(const cv::Mat& frame,
                       int expected_total_targets,
                       const std::vector<PieceColor>& color_order,
                       VisionResult* result,
                       std::string* error) const;
  // Run the advanced placement/command half after targets have been supplied,
  // either by ProcessAdvanced or by a manual LabelMe override.  The advanced
  // entry point lets the planner combine an expected total and a color order
  // with a manual correction set, mirroring CompleteRequiredPlanning.
  bool CompleteAdvancedPlanning(VisionResult* result,
                                int expected_total_targets,
                                const std::vector<PieceColor>& color_order,
                                std::string* error) const;

  // The kmeans stage is kept because the original project depended on it heavily,
  // but it is now implemented in-process instead of shelling out to Python.
  cv::Mat RunKMeans(const cv::Mat& frame) const;
  // BuildBinaryMask is the closest equivalent to the original image preprocessing
  // chain: cluster -> gray -> OTSU -> invert -> erode.
  // Calibration tools call this directly so their mask stays identical to the
  // runtime vision path.
  cv::Mat BuildBinaryMask(const cv::Mat& frame) const;

 private:
  void BuildBinaryArtifacts(const cv::Mat& frame, VisionResult* result) const;
  // Stable sorting is important because the planner only fixes the placement order.
  // If source-side same-color piece ordering drifts frame to frame, manual tuning and
  // diagnosis become much harder.
  void SortTargets(std::map<PieceColor, std::vector<Target>>* targets_by_color) const;
  bool PrepareTrayForFrame(const cv::Mat& working,
                           VisionResult* result,
                           calibration::TrayGridResult* tray) const;
  // Convert planner placements into final robot-space commands.
  // This is where pick/place planar transforms and the legacy green x-offset are applied.
  bool BuildCommands(const VisionResult& result,
                     const calibration::TrayGridResult* tray,
                     std::vector<RobotCommand>* commands,
                     PathOptimizationReport* path_report,
                     bool preserve_placement_order,
                     std::string* error) const;
  static double NormalizeAngle(double angle_rad);
  static double NormalizeAngleModuloPi(double angle_rad);
  static double NormalizeAngleModuloRightAngle(double angle_rad);

  AppConfig config_;
  TargetDetector detector_;
  LegacyStrategySolver strategy_solver_;
};

}  // namespace letbe
