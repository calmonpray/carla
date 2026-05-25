// Copyright (c) 2017 Computer Vision Center (CVC) at the Universitat Autonoma
// de Barcelona (UAB).
//
// This work is licensed under the terms of the MIT license.
// For a copy, see <https://opensource.org/licenses/MIT>.

#include <PxScene.h>

#include <algorithm>
#include <cmath>
#include <limits>

#include "Carla.h"
#include "Carla/Sensor/LivoxAviaLidar.h"
#include "Carla/Actor/ActorBlueprintFunctionLibrary.h"

#include <compiler/disable-ue4-macros.h>
#include "carla/ros2/ROS2.h"
#include <compiler/enable-ue4-macros.h>

#include "Engine/CollisionProfile.h"
#include "Misc/FileHelper.h"
#include "Misc/Paths.h"
#include "Runtime/Engine/Classes/Kismet/KismetMathLibrary.h"

namespace {
constexpr double kLivoxTimeEpsilon = 1e-9;
}

FActorDefinition ALivoxAviaLidar::GetSensorDefinition()
{
  return UActorBlueprintFunctionLibrary::MakeLidarDefinition(TEXT("livox_avia"));
}

ALivoxAviaLidar::ALivoxAviaLidar(const FObjectInitializer &ObjectInitializer)
  : Super(ObjectInitializer)
{
  PrimaryActorTick.bCanEverTick = true;
  RandomEngine = CreateDefaultSubobject<URandomEngine>(TEXT("RandomEngine"));
  SetSeed(Config.RandomSeed);
}

void ALivoxAviaLidar::Set(const FActorDescription &ActorDescription)
{
  ASensor::Set(ActorDescription);

  constexpr float TO_CENTIMETERS = 100.0f;

  const auto &Vars = ActorDescription.Variations;

  Config.Range =
      UActorBlueprintFunctionLibrary::RetrieveActorAttributeToFloat(
          TEXT("range"), Vars, 450.0f) * TO_CENTIMETERS;

  Config.PointsPerSecond = static_cast<uint32>(FMath::Max(
      0,
      UActorBlueprintFunctionLibrary::RetrieveActorAttributeToInt(
          TEXT("points_per_second"), Vars, 240000)));

  Config.AtmosphereAttenuationRate =
      UActorBlueprintFunctionLibrary::RetrieveActorAttributeToFloat(
          TEXT("atmosphere_attenuation_rate"), Vars, 0.004f);

  Config.RandomSeed =
      UActorBlueprintFunctionLibrary::RetrieveActorAttributeToInt(
          TEXT("noise_seed"), Vars, 0);

  Config.DropOffGeneralRate =
      UActorBlueprintFunctionLibrary::RetrieveActorAttributeToFloat(
          TEXT("dropoff_general_rate"), Vars, 0.0f);

  Config.DropOffIntensityLimit =
      UActorBlueprintFunctionLibrary::RetrieveActorAttributeToFloat(
          TEXT("dropoff_intensity_limit"), Vars, 0.0f);

  Config.DropOffAtZeroIntensity =
      UActorBlueprintFunctionLibrary::RetrieveActorAttributeToFloat(
          TEXT("dropoff_zero_intensity"), Vars, 0.0f);

  Config.NoiseStdDev =
      UActorBlueprintFunctionLibrary::RetrieveActorAttributeToFloat(
          TEXT("noise_stddev"), Vars, 0.0f);

  Config.DefaultIntensity =
      UActorBlueprintFunctionLibrary::RetrieveActorAttributeToFloat(
          TEXT("default_intensity"), Vars, 100.0f);

  Config.PatternDuration =
      UActorBlueprintFunctionLibrary::RetrieveActorAttributeToFloat(
          TEXT("pattern_duration"), Vars, 4.0f);

  Config.LoopPattern =
      UActorBlueprintFunctionLibrary::RetrieveActorAttributeToBool(
          TEXT("loop_pattern"), Vars, true);

  Config.RelativeTimestamp =
      UActorBlueprintFunctionLibrary::RetrieveActorAttributeToBool(
          TEXT("relative_timestamp"), Vars, false);

  Config.MaxPointsPerTick = UActorBlueprintFunctionLibrary::RetrieveActorAttributeToInt(
      TEXT("max_points_per_tick"), Vars, 20000);

  Config.CsvPath =
      UActorBlueprintFunctionLibrary::RetrieveActorAttributeToString(
          TEXT("csv_path"), Vars, TEXT(""));

  if (Config.CsvPath.IsEmpty())
  {
    Config.CsvPath = FPaths::Combine(FPaths::ProjectDir(), TEXT("LivoxCsv"), TEXT("avia.csv"));
  }

  SetSeed(Config.RandomSeed);

  DropOffBeta = 1.0f - Config.DropOffAtZeroIntensity;
  if (Config.DropOffIntensityLimit > std::numeric_limits<float>::epsilon())
  {
    DropOffAlpha = Config.DropOffAtZeroIntensity / Config.DropOffIntensityLimit;
  }
  else
  {
    DropOffAlpha = 0.0f;
  }
  DropOffGenActive = Config.DropOffGeneralRate > std::numeric_limits<float>::epsilon();

  LoadPatternCsv();
}

void ALivoxAviaLidar::ConfigureOutputLayout()
{
  uint32 ChannelCount = 1u;
  for (const auto &Sample : Pattern)
  {
    ChannelCount = FMath::Max(ChannelCount, static_cast<uint32>(Sample.Line) + 1u);
  }

  LivoxLidarData = FLivoxLidarData(ChannelCount);
  PointsPerChannel.assign(ChannelCount, 0u);
}

uint32 ALivoxAviaLidar::ComputeMaxPointsPerTick(float DeltaTime) const
{
  if (DeltaTime <= 0.0f || Config.PointsPerSecond == 0u || Config.MaxPointsPerTick <= 0)
  {
    return 0u;
  }

  const uint32 RequestedPoints = FMath::RoundHalfFromZero(
      static_cast<float>(Config.PointsPerSecond) * DeltaTime);

  return static_cast<uint32>(FMath::Clamp(
      static_cast<int32>(RequestedPoints),
      0,
      FMath::Max(0, Config.MaxPointsPerTick)));
}

void ALivoxAviaLidar::NormalizePatternTiming()
{
  PatternCycleDuration = 0.0;

  if (Pattern.empty())
  {
    return;
  }

  std::stable_sort(
      Pattern.begin(),
      Pattern.end(),
      [](const FLivoxPatternSample &Lhs, const FLivoxPatternSample &Rhs) {
        return Lhs.RawTime < Rhs.RawTime;
      });

  const double FirstRawTime = Pattern.front().RawTime;
  for (auto &Sample : Pattern)
  {
    Sample.RawTime = std::max(0.0, Sample.RawTime - FirstRawTime);
  }

  double MeanStep = 0.0;
  uint32 PositiveStepCount = 0u;
  for (size_t Index = 1u; Index < Pattern.size(); ++Index)
  {
    const double Delta = Pattern[Index].RawTime - Pattern[Index - 1u].RawTime;
    if (Delta > kLivoxTimeEpsilon)
    {
      MeanStep += Delta;
      ++PositiveStepCount;
    }
  }

  if (PositiveStepCount > 0u)
  {
    MeanStep /= static_cast<double>(PositiveStepCount);
  }

  double SourceCycleDuration = 0.0;
  if (PositiveStepCount > 0u)
  {
    SourceCycleDuration = Pattern.back().RawTime + MeanStep;
  }
  else if (Pattern.size() > 1u && Config.PointsPerSecond > 0u)
  {
    SourceCycleDuration = static_cast<double>(Pattern.size()) /
        static_cast<double>(Config.PointsPerSecond);
  }
  else
  {
    SourceCycleDuration = std::max(0.0, static_cast<double>(Config.PatternDuration));
  }

  const double RequestedCycleDuration = Config.PatternDuration > 0.0f
      ? static_cast<double>(Config.PatternDuration)
      : SourceCycleDuration;

  PatternCycleDuration = RequestedCycleDuration > kLivoxTimeEpsilon
      ? RequestedCycleDuration
      : std::max(SourceCycleDuration, 1.0);

  if (SourceCycleDuration <= kLivoxTimeEpsilon)
  {
    const double Step = PatternCycleDuration /
        static_cast<double>(std::max<size_t>(Pattern.size(), 1u));
    for (size_t Index = 0u; Index < Pattern.size(); ++Index)
    {
      Pattern[Index].PatternTime = Step * static_cast<double>(Index);
    }
    return;
  }

  const double TimeScale = PatternCycleDuration / SourceCycleDuration;
  for (auto &Sample : Pattern)
  {
    Sample.PatternTime = Sample.RawTime * TimeScale;
  }
}

void ALivoxAviaLidar::ResetPatternState()
{
  PatternIndex = 0u;
  CurrentPatternTime = 0.0;
  SensorElapsedTime = 0.0;
  PatternExhausted = Pattern.empty();
}

void ALivoxAviaLidar::LoadPatternCsv()
{
  Pattern.clear();
  PatternCycleDuration = 0.0;

  TArray<FString> Lines;
  if (!FFileHelper::LoadFileToStringArray(Lines, *Config.CsvPath))
  {
    UE_LOG(LogCarla, Error, TEXT("LivoxAviaLidar: failed to read csv_path=%s"), *Config.CsvPath);
    ConfigureOutputLayout();
    ResetPatternState();
    return;
  }

  Pattern.reserve(static_cast<size_t>(Lines.Num()));

  for (const FString &Line : Lines)
  {
    FString Trimmed = Line;
    Trimmed.TrimStartAndEndInline();

    if (Trimmed.IsEmpty())
    {
      continue;
    }

    if (Trimmed.StartsWith(TEXT("time")) || Trimmed.StartsWith(TEXT("#")))
    {
      continue;
    }

    FLivoxPatternSample Sample;
    if (ParseCsvLine(Trimmed, Sample))
    {
      Pattern.emplace_back(Sample);
    }
  }

  if (Pattern.empty())
  {
    UE_LOG(LogCarla, Error, TEXT("LivoxAviaLidar: CSV loaded but no valid samples: %s"), *Config.CsvPath);
    ConfigureOutputLayout();
    ResetPatternState();
    return;
  }

  NormalizePatternTiming();
  ConfigureOutputLayout();
  ResetPatternState();

  UE_LOG(
      LogCarla,
      Log,
      TEXT("LivoxAviaLidar: loaded %d samples, %d channels, cycle %.6fs from %s"),
      static_cast<int32>(Pattern.size()),
      static_cast<int32>(PointsPerChannel.size()),
      PatternCycleDuration,
      *Config.CsvPath);
}

bool ALivoxAviaLidar::ParseCsvLine(const FString &Line, FLivoxPatternSample &OutSample) const
{
  TArray<FString> Parts;
  Line.ParseIntoArray(Parts, TEXT(","), true);

  if (Parts.Num() < 4)
  {
    return false;
  }

  for (FString &Part : Parts)
  {
    Part.TrimStartAndEndInline();
  }

  const double Time = FCString::Atod(*Parts[0]);
  const float Azimuth = FCString::Atof(*Parts[1]);
  const float Zenith = FCString::Atof(*Parts[2]);
  const float Elevation = Zenith - 90.0f;
  const int32 LineIndex = FCString::Atoi(*Parts[3]);

  OutSample.RawTime = Time;
  OutSample.PatternTime = 0.0;
  OutSample.AzimuthDeg = Azimuth;
  OutSample.ElevationDeg = Elevation;
  OutSample.Line = static_cast<uint8_t>(FMath::Clamp(LineIndex, 0, 255));

  return true;
}

void ALivoxAviaLidar::DownsampleScheduledSamples(
    uint32 MaxPointsThisTick,
    std::vector<FLivoxScheduledSample> &Samples) const
{
  if (MaxPointsThisTick == 0u || Samples.size() <= MaxPointsThisTick)
  {
    return;
  }

  std::vector<FLivoxScheduledSample> ReducedSamples;
  ReducedSamples.reserve(MaxPointsThisTick);

  const size_t OriginalCount = Samples.size();
  for (uint32 Index = 0u; Index < MaxPointsThisTick; ++Index)
  {
    const size_t SelectedIndex =
        (static_cast<size_t>(Index) * OriginalCount) / static_cast<size_t>(MaxPointsThisTick);
    ReducedSamples.emplace_back(Samples[SelectedIndex]);
  }

  Samples = std::move(ReducedSamples);
}

void ALivoxAviaLidar::CollectPatternSamples(
    float DeltaTime,
    std::vector<FLivoxScheduledSample> &OutSamples)
{
  OutSamples.clear();

  const double TickDuration = std::max(0.0, static_cast<double>(DeltaTime));
  const double TickStartSensorTime = SensorElapsedTime;
  const uint32 MaxPointsThisTick = ComputeMaxPointsPerTick(DeltaTime);

  if (Pattern.empty() || PatternCycleDuration <= kLivoxTimeEpsilon || MaxPointsThisTick == 0u)
  {
    SensorElapsedTime += TickDuration;
    return;
  }

  if (PatternExhausted)
  {
    SensorElapsedTime += TickDuration;
    return;
  }

  double RemainingTime = TickDuration;
  double ElapsedInTick = 0.0;
  double Phase = CurrentPatternTime;

  while (RemainingTime > kLivoxTimeEpsilon && !PatternExhausted)
  {
    const double PhaseEnd = std::min(Phase + RemainingTime, PatternCycleDuration);

    while (PatternIndex < Pattern.size())
    {
      const auto &Sample = Pattern[PatternIndex];
      if (Sample.PatternTime + kLivoxTimeEpsilon < Phase)
      {
        ++PatternIndex;
        continue;
      }
      if (Sample.PatternTime >= PhaseEnd - kLivoxTimeEpsilon)
      {
        break;
      }

      const double TickOffset = ElapsedInTick + (Sample.PatternTime - Phase);
      OutSamples.push_back({
          &Sample,
          TickStartSensorTime + TickOffset,
          TickOffset});
      ++PatternIndex;
    }

    const double ConsumedTime = PhaseEnd - Phase;
    RemainingTime -= ConsumedTime;
    ElapsedInTick += ConsumedTime;
    Phase = PhaseEnd;

    if (Phase >= PatternCycleDuration - kLivoxTimeEpsilon)
    {
      if (!Config.LoopPattern)
      {
        PatternExhausted = true;
        Phase = PatternCycleDuration;
        PatternIndex = Pattern.size();
        break;
      }

      Phase = 0.0;
      PatternIndex = 0u;
    }
  }

  DownsampleScheduledSamples(MaxPointsThisTick, OutSamples);

  SensorElapsedTime += TickDuration;
  if (Config.LoopPattern && PatternCycleDuration > kLivoxTimeEpsilon)
  {
    CurrentPatternTime = std::fmod(CurrentPatternTime + TickDuration, PatternCycleDuration);
    if (CurrentPatternTime < 0.0)
    {
      CurrentPatternTime += PatternCycleDuration;
    }
  }
  else
  {
    CurrentPatternTime = std::min(CurrentPatternTime + TickDuration, PatternCycleDuration);
  }
}

void ALivoxAviaLidar::PostPhysTick(UWorld *World, ELevelTick TickType, float DeltaTime)
{
  TRACE_CPUPROFILER_EVENT_SCOPE(ALivoxAviaLidar::PostPhysTick);

  static_cast<void>(World);
  static_cast<void>(TickType);

  SimulateLivoxAvia(DeltaTime);

  auto DataStream = GetDataStream(*this);

  {
    TRACE_CPUPROFILER_EVENT_SCOPE_STR("Send Livox Avia Stream");
    DataStream.SerializeAndSend(*this, LivoxLidarData, DataStream.PopBufferFromPool());
  }

#if defined(WITH_ROS2)
  auto ROS2 = carla::ros2::ROS2::GetInstance();
  if (ROS2->IsEnabled())
  {
    TRACE_CPUPROFILER_EVENT_SCOPE_STR("ROS2 Send Livox Avia");
    AActor *ParentActor = GetAttachParentActor();
    auto Transform = (ParentActor)
        ? GetActorTransform().GetRelativeTransform(ParentActor->GetActorTransform())
        : GetActorTransform();
    ROS2->ProcessDataFromLivoxLidar(DataStream.GetSensorType(), Transform, LivoxLidarData, this);
  }
#endif
}

void ALivoxAviaLidar::SimulateLivoxAvia(float DeltaTime)
{
  TRACE_CPUPROFILER_EVENT_SCOPE(ALivoxAviaLidar::SimulateLivoxAvia);

  if (PointsPerChannel.empty())
  {
    ConfigureOutputLayout();
  }

  std::fill(PointsPerChannel.begin(), PointsPerChannel.end(), 0u);
  LivoxLidarData.ResetMemory(PointsPerChannel);

  std::vector<FLivoxScheduledSample> ScheduledSamples;
  CollectPatternSamples(DeltaTime, ScheduledSamples);

  if (ScheduledSamples.empty())
  {
    LivoxLidarData.SetHorizontalAngle(0.0f);
    LivoxLidarData.WriteChannelCount(PointsPerChannel);
    return;
  }

  FCollisionQueryParams TraceParams(FName(TEXT("LivoxAvia_Trace")), true, this);
  TraceParams.bTraceComplex = true;
  TraceParams.bReturnPhysicalMaterial = false;

  const FTransform ActorTransf = GetTransform();
  const FVector LidarBodyLoc = ActorTransf.GetLocation();
  const FRotator LidarBodyRot = ActorTransf.Rotator();
  const double WorldTime = GetWorld() != nullptr
      ? static_cast<double>(GetWorld()->GetTimeSeconds())
      : SensorElapsedTime;
  const double TickStartWorldTime = WorldTime - static_cast<double>(DeltaTime);

  auto *PhysicsScene = GetWorld() != nullptr ? GetWorld()->GetPhysicsScene() : nullptr;
  auto *PxScene = PhysicsScene != nullptr ? PhysicsScene->GetPxScene() : nullptr;

  if (PxScene != nullptr)
  {
    PxScene->lockRead();
  }

  for (const auto &ScheduledSample : ScheduledSamples)
  {
    FLivoxLidarDetection Detection;
    const double PointTimestamp = Config.RelativeTimestamp
        ? ScheduledSample.SensorTime
        : TickStartWorldTime + ScheduledSample.TickOffset;

    if (!ShootLivoxSample(
            *ScheduledSample.PatternSample,
            ActorTransf,
            LidarBodyLoc,
            LidarBodyRot,
            TraceParams,
            PointTimestamp,
            Detection))
    {
      continue;
    }

    if (!PostprocessDetection(Detection))
    {
      continue;
    }

    const uint32 ChannelIndex = Detection.line < PointsPerChannel.size()
        ? static_cast<uint32>(Detection.line)
        : static_cast<uint32>(PointsPerChannel.size() - 1u);
    ++PointsPerChannel[ChannelIndex];
    LivoxLidarData.WritePointSync(Detection);
  }

  if (PxScene != nullptr)
  {
    PxScene->unlockRead();
  }

  LivoxLidarData.SetHorizontalAngle(0.0f);
  LivoxLidarData.WriteChannelCount(PointsPerChannel);
}

bool ALivoxAviaLidar::ShootLivoxSample(
    const FLivoxPatternSample &Sample,
    const FTransform &ActorTransf,
    const FVector &LidarBodyLoc,
    const FRotator &LidarBodyRot,
    const FCollisionQueryParams &TraceParams,
    double PointTimestamp,
    FLivoxLidarDetection &OutDetection)
{
  if (GetWorld() == nullptr)
  {
    return false;
  }

  FHitResult HitInfo(ForceInit);

  const FRotator LaserRot(Sample.ElevationDeg, Sample.AzimuthDeg, 0.0f);
  const FRotator ResultRot = UKismetMathLibrary::ComposeRotators(LaserRot, LidarBodyRot);

  const FVector EndTrace = Config.Range * UKismetMathLibrary::GetForwardVector(ResultRot) + LidarBodyLoc;

  if (!GetWorld()->LineTraceSingleByChannel(
          HitInfo,
          LidarBodyLoc,
          EndTrace,
          ECC_GameTraceChannel2,
          TraceParams,
          FCollisionResponseParams::DefaultResponseParam))
  {
    return false;
  }

  const FVector SensorPoint = ActorTransf.Inverse().TransformPosition(HitInfo.ImpactPoint);

  OutDetection.x = SensorPoint.X;
  OutDetection.y = SensorPoint.Y;
  OutDetection.z = SensorPoint.Z;
  OutDetection.intensity = ComputeIntensity(SensorPoint);
  OutDetection.tag = 0u;
  OutDetection.line = Sample.Line;
  OutDetection.timestamp = PointTimestamp;

  return true;
}

float ALivoxAviaLidar::ComputeIntensity(const FVector &SensorPoint) const
{
  const float DistanceCm = SensorPoint.Size();
  const float DistanceM = DistanceCm / 100.0f;
  const float AbsAtm = std::exp(-Config.AtmosphereAttenuationRate * DistanceM);

  return FMath::Clamp(Config.DefaultIntensity * AbsAtm, 0.0f, 255.0f);
}

bool ALivoxAviaLidar::PostprocessDetection(FLivoxLidarDetection &Detection) const
{
  if (DropOffGenActive && RandomEngine->GetUniformFloat() < Config.DropOffGeneralRate)
  {
    return false;
  }

  if (Config.NoiseStdDev > std::numeric_limits<float>::epsilon())
  {
    FVector P(Detection.x, Detection.y, Detection.z);
    const FVector ForwardVector = P.GetSafeNormal();
    const FVector Noise = ForwardVector * RandomEngine->GetNormalDistribution(0.0f, Config.NoiseStdDev);
    P += Noise;
    Detection.x = P.X;
    Detection.y = P.Y;
    Detection.z = P.Z;
  }

  if (Config.DropOffIntensityLimit <= std::numeric_limits<float>::epsilon())
  {
    return true;
  }

  if (Detection.intensity > Config.DropOffIntensityLimit)
  {
    return true;
  }

  return RandomEngine->GetUniformFloat() < DropOffAlpha * Detection.intensity + DropOffBeta;
}
