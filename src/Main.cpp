// Copyright (c) Tyler Veness
// Copyright (c) Gold856

#include <benchmark/benchmark.h>

#include <wpi/array.h>
#include <wpi/print.h>

#include <frc/estimator/DifferentialDrivePoseEstimator.h>
#include <frc/estimator/DifferentialDrivePoseEstimator3d.h>
#include <frc/geometry/Ellipse2d.h>
#include <frc/geometry/Pose2d.h>
#include <frc/geometry/Pose3d.h>
#include <frc/geometry/Rotation2d.h>
#include <frc/geometry/Rotation3d.h>
#include <frc/kinematics/DifferentialDriveOdometry.h>
#include <frc/kinematics/DifferentialDriveOdometry3d.h>
#include <frc/kinematics/SD2.h>
#include <frc/kinematics/SwerveDesaturator.h>
#include <frc/kinematics/SwerveDriveKinematics.h>
#include <units/length.h>
#include <units/math.h>
#include <units/time.h>
frc::ChassisSpeeds continuousSpeeds{4_mps, 0_mps, 3_rad_per_s};
units::second_t dt = 0.02_s;
units::meters_per_second_t maxModuleSpeed = 1_mps;
wpi::array<frc::Translation2d, 4> modules{
    frc::Translation2d{1_m, 1_m}, frc::Translation2d{1_m, -1_m},
    frc::Translation2d{-1_m, 1_m}, frc::Translation2d{-1_m, -1_m}};
frc::SwerveDriveKinematics<4> kinematics{modules};
void SwerveDesaturator_FullSolve(benchmark::State& state) {
  for (auto _ : state) {
    frc::SwerveDesaturator::DesaturatedDiscretize(continuousSpeeds, dt,
                                                  maxModuleSpeed, modules);
  }
}
BENCHMARK(SwerveDesaturator_FullSolve);

void SwerveDesaturator_SD2(benchmark::State& state) {
  for (auto _ : state) {
    sd2::DesaturatedDiscretize(continuousSpeeds, dt, maxModuleSpeed, modules);
  }
}
BENCHMARK(SwerveDesaturator_SD2);

void SwerveDesaturator_Separate(benchmark::State& state) {
  for (auto _ : state) {
    frc::ChassisSpeeds discretized =
        frc::ChassisSpeeds::Discretize(continuousSpeeds, dt);
    wpi::array<frc::SwerveModuleState, 4> moduleStates =
        kinematics.ToSwerveModuleStates(discretized);
    kinematics.DesaturateWheelSpeeds(&moduleStates, maxModuleSpeed);
  }
}
BENCHMARK(SwerveDesaturator_Separate);

BENCHMARK_MAIN();