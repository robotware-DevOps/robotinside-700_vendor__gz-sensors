////////// 2025.08.20 by Noh begin
#ifndef GZ_SENSORS_MULTIANCHORSENSOR_HH_
#define GZ_SENSORS_MULTIANCHORSENSOR_HH_

#include <memory>
#include <string>
#include <chrono>
#include <mutex>

#include <sdf/Sensor.hh>
#include <gz/common/Event.hh>
#include <gz/math/Pose3.hh>
////////// 2025.08.20. by Noh begin
#include <gz/rendering/RenderingIface.hh>
#include <gz/rendering/GpuRays.hh>
////////// end
#include <gz/utils/SuppressWarning.hh>

#include <gz/sensors/Lidar.hh>

#ifndef GZ_SENSORS_MULTIANCHOR_VISIBLE
  #define GZ_SENSORS_MULTIANCHOR_VISIBLE
#endif

namespace gz {
namespace sensors {

class GZ_SENSORS_MULTIANCHOR_VISIBLE MultiAnchorSensor final : public Lidar
{
  public: MultiAnchorSensor();
  public: ~MultiAnchorSensor() override;

  /// Load parameters from SDF and keep layout minimal (range[, azimuth]).
  public: bool Load(const sdf::Sensor &_sdf) override;

  /// Bind (or rebind) to a rendering scene and (re)create GUI rays.
  public: void SetScene(gz::rendering::ScenePtr _scene) override;

  /// Compute (range, azimuth) → apply noise → publish LaserScan.
  public: bool Update(const std::chrono::steady_clock::duration &_now) override;

  /// Raw-frame subscription (same signature as Lidar).
  public: gz::common::ConnectionPtr ConnectNewLidarFrame(
      std::function<void(const float *_scan,
                         unsigned int _width,
                         unsigned int _height,
                         unsigned int _channels,
                         const std::string &/*_format*/)> _subscriber) override;

  //////// 2025.08.20. by Noh begin
  /// Keep active when there are consumers; prevents render-thread deactivation
  /// while avoiding unnecessary work if nobody subscribes.
  public: bool HasConnections() const override;
  //////// end

  /// Access underlying GpuRays (debug).
  public: gz::rendering::GpuRaysPtr GpuRays() const;

  /// GPU callback: we only keep GUI pose in sync (data path is in Update()).
  public: void OnNewLidarFrame(const float *_scan,
                               unsigned int _width,
                               unsigned int _height,
                               unsigned int _channels,
                               const std::string &_format);

  //////// 2025.08.20. by Noh begin
  /// Build (or rebuild) a simple GpuRays node for GUI.
  public: bool CreateMultiAnchor();

  /// Destroy GpuRays safely.
  public: void RemoveGpuRays(gz::rendering::ScenePtr _scene);
  //////// end

  /// Fill laserBuffer with per-anchor range/azimuth (no noise here).
  public: void SimulateMultiAnchorFrame();

  private: class MultiAnchorSensorPrivate;
  GZ_UTILS_WARN_IGNORE__DLL_INTERFACE_MISSING
  private: std::unique_ptr<MultiAnchorSensorPrivate> dataPtr;
  GZ_UTILS_WARN_RESUME__DLL_INTERFACE_MISSING
};

}  // namespace sensors
}  // namespace gz

#endif  // GZ_SENSORS_MULTIANCHORSENSOR_HH_
////////// end