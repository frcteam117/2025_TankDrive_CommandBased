package frc.robot.util;

import java.util.function.DoubleConsumer;
import org.littletonrobotics.junction.networktables.LoggedNetworkNumber;

public class TunableDouble {
  private final LoggedNetworkNumber loggedNetworkNumber;
  private final String key;
  private DoubleConsumer setter;
  private double lastValue;

  /**
   * Wrapper for {@code LoggedNetworkNumber}. {@code "/Tuning/"} is added to the start of the key.
   * The {@code updateIfChanged} method should be called periodically to update the value and call
   * the {@code setter} function. This is intended for use when there is a setter function that
   * needs to called to update the value. If your double is only a variable in the code, use {@code
   * LoggedNetworkNumber}.
   */
  public TunableDouble(DoubleConsumer setter, String key, double defaultValue) {
    this.setter = setter;
    this.key = "/Tuning/" + key;
    loggedNetworkNumber = new LoggedNetworkNumber(this.key, defaultValue);
    lastValue = loggedNetworkNumber.get();
    updateIfChanged(true);
  }

  public final void updateIfChanged() {
    updateIfChanged(false);
  }

  public final void updateIfChanged(boolean forceUpdate) {
    double newValue = loggedNetworkNumber.get();
    if (!(newValue == lastValue) || forceUpdate) {
      System.out.println("Value for " + key + " changed from " + lastValue + " to " + newValue);
      setter.accept(newValue);
      lastValue = newValue;
    }
  }

  public final void setValue(double value) {
    loggedNetworkNumber.set(value);
  }

  public double get() {
    return lastValue;
  }

  public void updateSetter(DoubleConsumer setter) {
    this.setter = setter;
  }
}
