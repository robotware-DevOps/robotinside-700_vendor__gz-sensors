////////// 2025.08.20. by Noh begin
#include "gz/sensors/MultiAnchorSensor.hh"

#include <algorithm>
#include <cmath>
#include <limits>
#include <cstring>
#include <mutex>

#include <gz/common/Console.hh>
#include <gz/common/Profiler.hh>
#include <gz/math/Helpers.hh>   // GZ_PI
#include <gz/math/Vector3.hh>
#include <gz/rendering/Scene.hh>
#include <gz/rendering/RenderTypes.hh>
#include <gz/rendering/Visual.hh>

using namespace gz;
using namespace sensors;

//////////////////////////////////////////////////
// Private data
class MultiAnchorSensor::MultiAnchorSensorPrivate
{
  public: MultiAnchorSensorPrivate() = default;

  // Local raw-frame event (Lidar signature)
  public: gz::common::EventT<void(const float*,
                                  unsigned int,
                                  unsigned int,
                                  unsigned int,
                                  const std::string&)> lidarEvent;

  // Buffer bookkeeping
  public: std::size_t laserBufferCount{0};

  // Rendering resources (for GUI)
  public: gz::rendering::GpuRaysPtr gpuRays;
  public: gz::common::ConnectionPtr lidarFrameConnection;

  // Thread-safety for SetScene/rebuilds
  public: std::mutex sceneMutex;
};

//////////////////////////////////////////////////
MultiAnchorSensor::MultiAnchorSensor()
  : Lidar(), dataPtr(std::make_unique<MultiAnchorSensorPrivate>())
{
}

//////////////////////////////////////////////////
MultiAnchorSensor::~MultiAnchorSensor()
{
  this->RemoveGpuRays(this->Scene());
}

//////////////////////////////////////////////////
bool MultiAnchorSensor::Load(const sdf::Sensor &_sdf)
{
  if (!this->Lidar::Load(_sdf))
  {
    gzerr << "[MultiAnchorSensor] Lidar::Load() failed.\n";
    return false;
  }
  // NOTE: We do not force channel count here; Lidar has no setter.
  // ch0 = range; if ChannelCount() >= 2 then ch1 = azimuth.
  return true;
}

//////////////////////////////////////////////////
void MultiAnchorSensor::SetScene(gz::rendering::ScenePtr _scene)
{
  std::lock_guard<std::mutex> lk(this->dataPtr->sceneMutex);

  // Bind scene using base
  RenderingSensor::SetScene(_scene);

  // (Re)create GUI node on first bind or when scene changes
  if (_scene)
    this->CreateMultiAnchor();
}

//////////////////////////////////////////////////
bool MultiAnchorSensor::CreateMultiAnchor()
{
  auto scene = this->Scene();
  if (!scene)
    return false;

  this->RemoveGpuRays(scene);

  // Create a simple GpuRays node under our sensor name
  this->dataPtr->gpuRays = scene->CreateGpuRays(this->Name());
  if (!this->dataPtr->gpuRays)
    return false;

  // Uniform fan for GUI readability
  this->dataPtr->gpuRays->SetAngleMin(-GZ_PI);
  this->dataPtr->gpuRays->SetAngleMax(+GZ_PI);
  this->dataPtr->gpuRays->SetVerticalAngleMin(0.0);
  this->dataPtr->gpuRays->SetVerticalAngleMax(0.0);

  // Horizontal rays = #anchors (>=1), vertical = 1
  const auto &anchors = this->Anchors();
  const unsigned int hCount =
      std::max<unsigned int>(1u, static_cast<unsigned int>(anchors.size()));
  this->dataPtr->gpuRays->SetRayCount(hCount);
  this->dataPtr->gpuRays->SetVerticalRayCount(1u);

  // Place at current sensor pose
  this->dataPtr->gpuRays->SetLocalPose(this->Pose());
  scene->RootVisual()->AddChild(this->dataPtr->gpuRays);
  this->dataPtr->gpuRays->SetVisibilityMask(this->VisibilityMask());

  // Wire GPU → (we only sync pose here; data path is in Update())
  this->dataPtr->lidarFrameConnection =
      this->dataPtr->gpuRays->ConnectNewGpuRaysFrame(
        std::bind(&MultiAnchorSensor::OnNewLidarFrame, this,
                  std::placeholders::_1, std::placeholders::_2,
                  std::placeholders::_3, std::placeholders::_4,
                  std::placeholders::_5));

  return true;
}

void MultiAnchorSensor::RemoveGpuRays(gz::rendering::ScenePtr _scene)
{
  //////// 2025.08.20. by Noh begin
  if (this->dataPtr->gpuRays)
  {
    if (_scene) _scene->DestroySensor(this->dataPtr->gpuRays);
    this->dataPtr->gpuRays.reset();
  }
  this->dataPtr->lidarFrameConnection.reset();
}

//////////////////////////////////////////////////
// Keep GUI node pose in sync (data path stays in Update()).
void MultiAnchorSensor::OnNewLidarFrame(const float */*_scan*/,
                                        unsigned int /*_width*/,
                                        unsigned int /*_height*/,
                                        unsigned int /*_channels*/,
                                        const std::string &/*_format*/)
{
  if (this->dataPtr->gpuRays)
    this->dataPtr->gpuRays->SetLocalPose(this->Pose());
}

//////////////////////////////////////////////////
// Compute (range, azimuth) into laserBuffer (no noise here).
void MultiAnchorSensor::SimulateMultiAnchorFrame()
{
  GZ_PROFILE("MultiAnchorSensor::SimulateMultiAnchorFrame");

  const unsigned int w  = this->RayCount();
  const unsigned int h  = this->VerticalRayCount();
  const unsigned int kC = this->ChannelCount();
  const auto &anchors  = this->Anchors();
  const std::size_t N  = anchors.size();

  if (static_cast<std::size_t>(w) * static_cast<std::size_t>(h) != N)
  {
    gzerr << "[MultiAnchorSensor] RayCount(" << w
          << ")*VerticalRayCount(" << h
          << ") != anchors.size(" << N << "). Skip.\n";
    return;
  }

  // Grow buffer only when needed (no shrink to avoid churn)
  const std::size_t need = std::max<unsigned int>(1u, kC) *
                           static_cast<std::size_t>(w) *
                           static_cast<std::size_t>(h);
  if (!this->laserBuffer || this->dataPtr->laserBufferCount < need)
  {
    if (this->laserBuffer) delete [] this->laserBuffer;
    this->laserBuffer = new float[need];
    this->dataPtr->laserBufferCount = need;
  }
  // Initialize exactly the span we will publish
  std::fill(this->laserBuffer, this->laserBuffer + need, 0.0f);

  // Bounds & pose once
  const double rmin = this->RangeMin();
  const double rmax = this->RangeMax();
  const auto pose  = this->dataPtr->gpuRays->WorldPose();
  const auto P     = pose.Pos();

    // azimuth
  //const double Y   = pose.Rot().Yaw();

  constexpr float kNaN = std::numeric_limits<float>::quiet_NaN();

 for (std::size_t i = 0; i < N; ++i)
  {
        // 거리 모델은 3D 유클리드 거리(센서 위치 P 와 앵커 위치 anchors[i]의 차)여야 함.
    const double dx=anchors[i].X()-P.X(), dy=anchors[i].Y()-P.Y(), dz=anchors[i].Z()-P.Z();
    const double d = std::sqrt(dx*dx + dy*dy + dz*dz);

    const bool ok  = (d >= rmin && d <= rmax);
    const std::size_t base = i * kC;

    this->laserBuffer[base + 0] = ok ? static_cast<float>(d) : kNaN;

      
    if (kC >= 2u)
    {
    // azimuth
      //this->laserBuffer[base + 1] = ok ? static_cast<float>(std::atan2(dy, dx) - Y + M_PI/2.0) : kNaN;
      this->laserBuffer[base + 1] = ok ? static_cast<float>(0.0) : kNaN;
    }
  }
}

//////////////////////////////////////////////////
bool MultiAnchorSensor::Update(const std::chrono::steady_clock::duration &_now)
{
  GZ_PROFILE("MultiAnchorSensor::Update");

  if (!this->initialized)
  {
    gzerr << "[MultiAnchorSensor] Not initialized, update ignored.\n";
    return false;
  }

  // Gate publishing until (a) we have subscribers and (b) a short warmup has passed.
  static std::chrono::steady_clock::duration warm_origin{0};

  if (warm_origin == std::chrono::steady_clock::duration::zero())
    warm_origin = _now;

  auto warm_dt = _now - warm_origin;

  // Wait ~0.5s of sim time and require at least one subscriber on transport
  if (!this->HasConnections() || warm_dt < std::chrono::seconds(2))
    return false;

  // (1) per-anchor (range, azimuth)
  this->SimulateMultiAnchorFrame();

  // (2) noise application (range + optional azimuth)
  // <- exactly one line as requested
  this->ApplyNoise();

  // (3) publish LaserScan via Lidar base
  const bool published = this->PublishLidarScan(_now);

  // Optional raw-frame notify (tools/tests may rely on it)
  if (this->dataPtr->lidarEvent.ConnectionCount() > 0)
  {
    const unsigned int w  = this->RayCount();
    const unsigned int h  = this->VerticalRayCount();
    const unsigned int c  = std::max<unsigned int>(1u, this->ChannelCount());
    this->dataPtr->lidarEvent(this->laserBuffer, w, h, c, "FLOAT32");
  }

  return published;
}

//////////////////////////////////////////////////
gz::common::ConnectionPtr MultiAnchorSensor::ConnectNewLidarFrame(
    std::function<void(const float *_scan,
                       unsigned int _width,
                       unsigned int _height,
                       unsigned int _channels,
                       const std::string &/*_format*/)> _subscriber)
{
  return this->dataPtr->lidarEvent.Connect(std::move(_subscriber));
}

//////////////////////////////////////////////////
gz::rendering::GpuRaysPtr MultiAnchorSensor::GpuRays() const
{
  return this->dataPtr->gpuRays;
}

//////////////////////////////////////////////////
bool MultiAnchorSensor::HasConnections() const
{
  // Active when transport (/scan) has subscribers, or tools subscribed locally.
  // If both are zero, allow render loop to deactivate us for efficiency.
  return this->Lidar::HasConnections() ||
         (this->dataPtr->lidarEvent.ConnectionCount() > 0);
}
/////////// end