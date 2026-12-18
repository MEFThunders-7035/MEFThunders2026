package frc.robot;

import com.fasterxml.jackson.databind.node.ShortNode;
import com.pathplanner.lib.auto.AutoBuilder;
import com.pathplanner.lib.auto.NamedCommands;
import com.revrobotics.spark.SparkMax;

import edu.wpi.first.cameraserver.CameraServer;
import edu.wpi.first.wpilibj.DataLogManager;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.LEDPattern;
import edu.wpi.first.wpilibj.XboxController;
import edu.wpi.first.wpilibj.XboxController.Button;
import edu.wpi.first.wpilibj.smartdashboard.SendableChooser;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.ConditionalCommand;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
import edu.wpi.first.wpilibj2.command.button.JoystickButton;
import frc.robot.commands.DriveAndFaceHubCommand;
import frc.robot.commands.DriveCommands;
import frc.robot.commands.FeederCommand;
import frc.robot.commands.RollerCommand;
//import frc.robot.commands.PlaceReefCommands;
import frc.robot.simulationSystems.PhotonSim;
import frc.robot.subsystems.*;
//import frc.robot.subsystems.ArmSubsystem.ArmPosition;
import java.util.Map;
import org.littletonrobotics.urcl.URCL;
// RobotContainer.java içinde (dosyanın en üstüne, eğer ekli değilse):
import edu.wpi.first.wpilibj2.command.ConditionalCommand;

public class RobotContainer {


private final LocalizationSubsystem localizationSubsystem = new LocalizationSubsystem(); // Add this line

// Ensure this matches whatever controller you are actually using!
private final CommandXboxController driverController = new CommandXboxController(0);

  // Shooter Test
  
  // Sürücü Kolu (Port 0) - BU TAKILI OLMALI
  private final CommandXboxController commandController = new CommandXboxController(0);
  private final XboxController controller = commandController.getHID();

  // Operatör Kolu (Port 1) - SPAM YAPAN KISIM BU
  // Eğer bilgisayara 2. kol takılı değilse, bu kod sürekli hata verir.
  // private final CommandXboxController secondCommandController = new CommandXboxController(1);
  // private final XboxController secondController = secondCommandController.getHID();

  private final SendableChooser<Command> autoChooser;
  private final DriveSubsystem driveSubsystem = new DriveSubsystem();
  private final ShooterEncoder shooterEncoder = new ShooterEncoder();
  // driveSubsystem ve shooterEncoder objelerini parametre olarak veriyoruz:
  private final ShooterSubsystem shooter = new ShooterSubsystem(shooterEncoder, driveSubsystem);
  private final ElevatorSubsystem elevator = new ElevatorSubsystem();
  private final RollerCommand rollerCommand = new RollerCommand();

  private final LEDSubsystem ledSubsystem = new LEDSubsystem();
  //private final ArmSubsystem armSubsystem = new ArmSubsystem();
  //private final CageSubsystem cageSubsystem = new CageSubsystem();

  //REACTIVATE AFTER FIXING ISSUE
  //private final IntakeSubsystem IntakeSubsystem = new IntakeSubsystem();

  private final MotorTestSubsystem m_motorTest = new MotorTestSubsystem();
    private final CommandXboxController m_driverController = new CommandXboxController(0);
  

  private final KrakenTestSubsystem m_krakenTest = new KrakenTestSubsystem();

  private final IntakeEncoder intakeEncoder = new IntakeEncoder();  

  private final IntakeSubsystem intakeSubsystem = new IntakeSubsystem(intakeEncoder);
  private final FeederCommand feederCommand = new FeederCommand();


  public RobotContainer() {
    setupNamedCommands();
    loggingInit();
    configureJoystickBindings();
    setDefaultCommands();
    autoChooser = AutoBuilder.buildAutoChooser();
    
    // Kamera yoksa kod çökmesin diye try-catch bloğu eklenebilir veya subsystem içinde halledilir.
    // PhotonCameraSystem.getAprilTagWithID(0); 
    
    SmartDashboard.putData("Auto Chooser", autoChooser);
    setupCamera();

    // Kameralardan gelen tahmini konumu sürekli olarak DriveSubsystem'e yedirir.
    // YENİ KOD:
/*driveSubsystem.setDefaultCommand(
    driveSubsystem.getDefaultCommand().alongWith(
        Commands.run(() -> {
            driveSubsystem.addVisionMeasurement(localizationSubsystem.getEstimatedGlobalPoseCam1(driveSubsystem.getPose()));
            driveSubsystem.addVisionMeasurement(localizationSubsystem.getEstimatedGlobalPoseCam2(driveSubsystem.getPose()));
        }) // SONDAN REQUIREMENT'I SİLDİK
    )
);*/
  }

  private void setupCamera() {
    try {
      CameraServer.startAutomaticCapture();
    } catch (Exception e) {
      System.out.println("USB Kamera başlatılamadı: " + e.getMessage());
    }
  }

  private void loggingInit() {
    DataLogManager.start();
    URCL.start(Map.of());
    DriverStation.startDataLog(DataLogManager.getLog());
  }

  public void simPeriodic() {
    PhotonSim.update(driveSubsystem.getPose());
  }

  private void setupNamedCommands() { 
    NamedCommands.registerCommand("SetX", driveSubsystem.setX());
    NamedCommands.registerCommand("IntakeDeploy", intakeSubsystem.deployAndRunCommand());
    NamedCommands.registerCommand("IntakeRetract", intakeSubsystem.stopAndRetractCommand());
    NamedCommands.registerCommand("Shoot", 
      Commands.parallel(
        
        // Şase komutu (İçinde addRequirements(shooter) OLMADIĞINA emin ol)
        /*new DriveAndFaceHubCommand(
            driveSubsystem, 
            shooter, 
            localizationSubsystem,
            () -> -driverController.getLeftY(), 
            () -> -driverController.getLeftX(), 
            () -> -driverController.getRightX()
        ),*/

        // Tek komutla hem nişan al hem volanları hızlandır (Çakışma bitti!)
        //shooter.aimAndShootCommand(),
        shooter.runShooterCommand(),

        rollerCommand.runRollerCommand(),

        // Bekleme ve Feeder sekansı
        Commands.sequence(
            Commands.waitSeconds(1.0), 
            //Commands.waitUntil(shooter::isAtTargetAngle),
            feederCommand.runFeederCommand()
      )
      ));
  }

  private void setDefaultCommands() {
    driveSubsystem.setDefaultCommand(DriveCommands.driveWithController(driveSubsystem, controller));
    ledSubsystem.setDefaultCommand(ledSubsystem.rainbowEffect());
    
    //armSubsystem.setDefaultCommand(armSubsystem.set(ArmSubsystem.ArmPosition.IDLE));
  }

  private void configureJoystickBindings() {
    // --- DRIVER CONTROLLER (PORT 0) ---

    
    //commandController.rightBumper().whileTrue(coralSubsystem.takeCoral());
    //commandController.leftBumper().whileTrue(coralSubsystem.throwCoral());
    
    //commandController.povRight().whileTrue(cageSubsystem.openCage());
    //commandController.povLeft().whileTrue(cageSubsystem.closeCage());
    
    // Start tuşuna basıldığında NavX Gyro'yu sıfırlar
    commandController.start().onTrue(Commands.runOnce(() -> driveSubsystem.zeroHeading()));

    // D-Pad SAĞ ok tuşuna basılı tutunca YUKARI kalsın
    //commandController.povRight().whileTrue(shooter.manualPivotUpCommand());
    
    // D-Pad SOL ok tuşuna basılı tutunca AŞAĞI insin
    //commandController.povLeft().whileTrue(shooter.manualPivotDownCommand());

    // --- YENİ EKLENEN KISIM: TURRET TOGGLE ---
    // X tuşuna basınca taret arama modu açılır/kapanır.
    //commandController.x().onTrue(Commands.runOnce(() -> m_turret.toggleSearch()));
    
    // RobotContainer.java -> configureJoystickBindings() içine ekleyin
    
    // NOT: X ve Y eksenlerini okurken Xbox kontrolcüsünde Y ekseni (ileri) eksi döndürdüğü için 
    // değerlerin önüne eksi koyduk. (Kendi standart sürüş komutunuzdaki eksenleri buraya da kopyalayabilirsiniz)
    // --- DRIVER CONTROLLER ---

    // Right Bumper'a basılı tutulduğunda otonom olarak Hub'a döner, 
    // ama sürücü sol analog ile robotu sahada gezdirmeye devam edebilir.
    // Sürücü RT'ye %50'den fazla bastığı sürece...
    driverController.rightTrigger(0.5).whileTrue(
      Commands.parallel(
        
        // Şase komutu (İçinde addRequirements(shooter) OLMADIĞINA emin ol)
        /*new DriveAndFaceHubCommand(
            driveSubsystem, 
            shooter, 
            localizationSubsystem,
            () -> -driverController.getLeftY(), 
            () -> -driverController.getLeftX(), 
            () -> -driverController.getRightX()
        ),*/

        // Tek komutla hem nişan al hem volanları hızlandır (Çakışma bitti!)
        //shooter.aimAndShootCommand(),
        shooter.runShooterCommand(),

        rollerCommand.runRollerCommand(),

        // Bekleme ve Feeder sekansı
        Commands.sequence(
            Commands.waitSeconds(1.0), 
            //Commands.waitUntil(shooter::isAtTargetAngle),
            feederCommand.runFeederCommand()
      )
      )
    );
    
        //driverController.leftTrigger(0.5).toggleOnTrue(shooter.reverseShooterCommand());
        /*driverController.x().onTrue(
        new ConditionalCommand(
            intakeSubsystem.stopAndRetractCommand(), // 1. Şart DOĞRUYSA: Intake dışarıdaysa durdur ve içeri çek
            intakeSubsystem.deployAndRunCommand(),   // 2. Şart YANLIŞSA: Intake içerideyse dışarı çıkar ve çalıştır
            intakeSubsystem::isIntakeDeployed        // 3. Kontrol edilen durum
        )
        );*/
        
        // configureBindings() metodu içinde:
        driverController.x().onTrue(
          new ConditionalCommand(
            intakeSubsystem.retractIntakeCommand(), // 1. Şart DOĞRUYSA: Dışarıdaysa sadece içeri çek (roller çalışmaz)
            intakeSubsystem.deployIntakeCommand(),  // 2. Şart YANLIŞSA: İçerideyse sadece dışarı çıkar (roller çalışmaz)
            intakeSubsystem::isIntakeDeployed       // 3. Kontrol edilen durum (position > 0.175)
          )
        );

        //driverController.a().whileTrue(intakeSubsystem.runIntakeCommand());

        // --- DIŞARI ATMA / KUSMA (LB İLE BASILI TUTMA) ---
        // leftBumper() -> Sol üst tuşa basılı tuttuğun sürece çalışır, çekince durur.
        //driverController.a().whileTrue(elevator.runElevatorCommand());
        //driverController.b().whileTrue(elevator.reverseElevatorCommand());
        //driverController.y().whileTrue(intakeSubsystem.runIntakeCommand());
        //m_driverController.x().whileTrue(m_motorTest.testMotorCommand());
        //m_driverController.x().whileTrue(m_krakenTest.testMotorCommand());
        //REACTIVATE AFTER FIXING ISSUE
        //driverController.y().whileTrue(IntakeSubsystem.runIntakeCommand());
        //driverController.y().whileTrue(shooter.testShooterMotorCommand());
        driverController.b().whileTrue(shooter.reverseShooterCommand());
        //driverController.a().whileTrue(intakeSubsystem.deployIntakeCommand());
        //driverController.b().whileTrue(intakeSubsystem.retractIntakeCommand());
        // RobotContainer.java içinde

        // m_operatorController veya kullandığınız kumanda objesi neyse onu kullanın.
        // Right Y ekseni genelde Axis 5'tir (Xbox kumandası için).
        shooter.setDefaultCommand(
            shooter.joystickPivotCommand(
                () -> driverController.getRightY()
            )
        );
    
    // --- OPERATOR CONTROLLER (PORT 1) ---
    // NOT: Bu kısmı 2. kol takılı olmadığı için yorum satırına aldım.
    // Eğer takarsanız baştaki // işaretlerini kaldırın.
    
    /*
    if (DriverStation.isJoystickConnected(1)) { // Ekstra güvenlik kontrolü
        secondCommandController.leftBumper().whileTrue(coralSubsystem.throwCoral());
        secondCommandController.back().whileTrue(coralSubsystem.moveBackwardForHelp());

        secondCommandController.a().whileTrue(
            Commands.parallel(
                // Komutlar...
            ));

        secondCommandController.x().whileTrue(
            Commands.parallel(
                // Komutlar...
            ));

        secondCommandController.rightBumper().whileTrue(
            Commands.parallel(
               // Komutlar...
            ));

        secondCommandController.rightTrigger(0.7).whileTrue(
            Commands.parallel(
                elevatorSubsystem.set(ElevatorPosition.L4)
            ));
    }
    */
  }

  public Command getAutonomousCommand() {
    return autoChooser.getSelected().andThen(driveSubsystem.drive(0, 0, 0));
  }
  
}