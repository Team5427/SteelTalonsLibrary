package team5427.frc.robot.io;

import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
import team5427.frc.robot.Constants.DriverConstants;

public class CharacterizationControls {
  private CommandXboxController joy;

  public CharacterizationControls() {
    joy = new CommandXboxController(DriverConstants.kCharacterizationJoystickPort);
    initalizeTriggers();
  }

  public CharacterizationControls(CommandXboxController joy) {
    this.joy = joy;
    initalizeTriggers();
  }

  private void initalizeTriggers() {
    
  }
}
