package frc.robot.util;

import edu.wpi.first.util.function.BooleanConsumer;
import org.littletonrobotics.junction.networktables.LoggedNetworkBoolean;

public class TunableBoolean {
  private final LoggedNetworkBoolean loggedNetworkBoolean;
  private final String key;
  private BooleanConsumer setter;
  private boolean lastValue;

  /**
   * Wrapper for {@code LoggedNetworkNumber}. {@code "/Tuning/"} is added to the start of the key.
   * The {@code updateIfChanged} method should be called periodically to update the value and call
   * the {@code setter} function. This is intended for use when there is a setter function that
   * needs to called to update the value. If your double is only a variable in the code, use {@code
   * LoggedNetworkNumber}.
   */
  public TunableBoolean(BooleanConsumer setter, String key, boolean defaultValue) {
    this.setter = setter;
    this.key = "/Tuning/" + key;
    loggedNetworkBoolean = new LoggedNetworkBoolean(this.key, defaultValue);
    lastValue = loggedNetworkBoolean.get();
    updateIfChanged(true);
  }

  public final void updateIfChanged() {
    updateIfChanged(false);
  }

  public final void updateIfChanged(boolean forceUpdate) {
    boolean newValue = loggedNetworkBoolean.get();
    if (!(newValue == lastValue) || forceUpdate) {
      System.out.println("Value for " + key + " changed from " + lastValue + " to " + newValue);
      setter.accept(newValue);
      lastValue = newValue;
    }
  }

  public final void setValue(boolean value) {
    loggedNetworkBoolean.set(value);
  }

  public boolean get() {
    return lastValue;
  }

  public void updateSetter(BooleanConsumer setter) {
    this.setter = setter;
  }
}
