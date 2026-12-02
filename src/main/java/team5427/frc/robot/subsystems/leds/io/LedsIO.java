package team5427.frc.robot.subsystems.leds.io;

import edu.wpi.first.wpilibj.util.Color;
import org.littletonrobotics.junction.AutoLog;

public interface LedsIO {
  @AutoLog
  public static class LedsIOInputs {
    public String colorHex = Color.kBlack.toHexString();
  }

  public void updateInputs(LedsIOInputs inputs);

  public void setPWM(double pwm);

  public void setColor(Color color);
}
