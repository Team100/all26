// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import edu.wpi.first.wpilibj.TimedRobot;
import edu.wpi.first.wpilibj.smartdashboard.SendableChooser;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import org.team100.lib.coherence.Cache;
import org.team100.lib.coherence.Takt;
import org.team100.lib.config.CurrentLimit;
import org.team100.lib.config.Friction;
import org.team100.lib.config.PIDConstants;
//import org.team100.lib.dynamics.p.PDynamics;
import org.team100.lib.hid.DriverXboxControl;
//import org.team100.lib.logging.Level;
import org.team100.lib.logging.LogPoller;
import org.team100.lib.logging.LoggerFactory;
import org.team100.lib.logging.Logging;
import org.team100.lib.logging.RobotLog;
//import org.team100.lib.logging.TotalCurrentLog;
import org.team100.lib.motor.MotorPhase;
import org.team100.lib.motor.NeutralMode100;
//import org.team100.lib.motor.ctre.KrakenX44Motor;
//import org.team100.lib.motor.ctre.Talon6Motor;
import org.team100.lib.motor.ctre.Falcon500Motor;
//import org.team100.lib.profile.r1.AccelLimitedVelocityProfileR1;
//import org.team100.lib.profile.r1.VelocityProfileR1;
//import org.team100.lib.reference.r1.VelocityProfileReferenceR1;
//import org.team100.lib.reference.r1.VelocityReferenceR1;
import org.team100.lib.util.CanId;
//import edu.wpi.first.math.filter.LinearFilter;
//import edu.wpi.first.math.geometry.Rotation2d;
//import edu.wpi.first.wpilibj.XboxController;
import edu.wpi.first.wpilibj2.command.CommandScheduler;


/**
 * The methods in this class are called automatically corresponding to each
 * mode, as described in
 * the TimedRobot documentation. If you change the name of this class or the
 * package after creating
 * this project, you must also update the Main.java file in the project.
 */
public class Robot extends TimedRobot {
  private static final String kDefaultAuto = "Default";
  private static final String kCustomAuto = "My Auto";
  private String m_autoSelected;
  private final RobotLog m_robotLog;
  private final SendableChooser<String> m_chooser = new SendableChooser<>();
  boolean MOTOR = true;
Falcon500Motor motor;
double m_setDutyCycle = 0;

DriverXboxControl contrl;
  /**
   * This function is run when the robot is first started up and should be used
   * for any
   * initialization code.
   */



  public Robot() {

    m_chooser.setDefaultOption("Default Auto", kDefaultAuto);
    m_chooser.addOption("My Auto", kCustomAuto);
    SmartDashboard.putData("Auto choices", m_chooser);

    LoggerFactory log = Logging.root();

    m_robotLog = new RobotLog(log);

   motor = new Falcon500Motor(log.name("motor"), m_robotLog.totalCurrentLog(), new CanId(36), NeutralMode100.COAST, 
    MotorPhase.FORWARD, new CurrentLimit(10,10), new Friction(0, 0, 0, 0), PIDConstants.zero());

    motor.encoder();

   contrl = new DriverXboxControl(log, 0);
  }




  /**
   * This function is called every 20 ms, no matter the mode. Use this for items
   * like diagnostics
   * that you want ran during disabled, autonomous, teleoperated and test.
   *
   * <p>
   * This runs after the mode specific periodic functions, but before LiveWindow
   * and
   * SmartDashboard integrated updating.
   */
  @Override
  public void robotPeriodic() {

    Takt.update();
    // takt basically is used to cache a timer which allows all readers to get the
    // same value of time. it updates once per loop which avoids injecting clock
    // jitter
    Cache.refresh();
    // this cache command is essentially allowing new data to be cached as the robot
    // continually runs.
    CommandScheduler.getInstance().run();
    // the scheduler is responsible for running commands in a specific order
    // Poll for logs after all the actuation is done
    LogPoller.log();

    if (m_setDutyCycle < 0.3) {
    m_setDutyCycle += 0.05;}
  
   
   double pos = contrl.leftX();
   System.out.println(pos);
  
   if(-0.3 < pos && pos < 0.3){
    motor.setDutyCycle(pos);}
    if(-0.3 > pos){
    motor.setDutyCycle(-0.3);}
    if(pos > 0.3){
    motor.setDutyCycle(0.3);}
  }

  /**
   * }
   * This autonomous (along with the chooser code above) shows how to select
   * between different
   * autonomous modes using the dashboard. The sendable chooser code works with
   * the Java
   * SmartDashboard. If you prefer the LabVIEW Dashboard, remove all of the
   * chooser code and
   * uncomment the getString line to get the auto name from the text box below the
   * Gyro
   *
   * <p>
   * You can add additional auto modes by adding additional comparisons to the
   * switch structure
   * below with additional strings. If using the SendableChooser make sure to add
   * them to the
   * chooser code above as well.
   */
  @Override
  public void autonomousInit() {
    m_autoSelected = m_chooser.getSelected();
    m_autoSelected = SmartDashboard.getString("Auto Selector", kDefaultAuto);
    System.out.println("Auto selected: " + m_autoSelected);
  }

  /** This function is called periodically during autonomous. */
  @Override
  public void autonomousPeriodic() {
    switch (m_autoSelected) {
      case kCustomAuto:
        // Put custom auto code here
        break;
      case kDefaultAuto:
      default:
        // Put default auto code here
        break;
    }
  }

  /** This function is called once when teleop is enabled. */
  @Override
  public void teleopInit() {
  }

  /** This function is called periodically during operator control. */
  @Override
  public void teleopPeriodic() {
  }

  /** This function is called once when the robot is disabled. */
  @Override
  public void disabledInit() {
  }

  /** This function is called periodically when disabled. */
  @Override
  public void disabledPeriodic() {
  }

  /** This function is called once when test mode is enabled. */
  @Override
  public void testInit() {
  }

  /** This function is called periodically during test mode. */
  @Override
  public void testPeriodic() {
  }

  /** This function is called once when the robot is first started up. */
  @Override
  public void simulationInit() {
  }

  /** This function is called periodically whilst in simulation. */
  @Override
  public void simulationPeriodic() {
  }
}
