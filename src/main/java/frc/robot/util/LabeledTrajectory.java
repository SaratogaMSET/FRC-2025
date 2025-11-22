package frc.robot.util;

import choreo.auto.AutoTrajectory;

public class LabeledTrajectory {
  String label;
  AutoTrajectory trajectory;

  public LabeledTrajectory(String label, AutoTrajectory trajectory) {
    this.label = label;
    this.trajectory = trajectory;
  }

  public String getLabel() {
    return label;
  }

  public AutoTrajectory getTrajectory() {
    return trajectory;
  }
}
