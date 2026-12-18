package frc.robot.commands;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.Constants.CameraConstants;
import frc.robot.subsystems.DriveSubsystem;
import frc.robot.subsystems.LocalizationSubsystem;
import frc.robot.subsystems.ShooterSubsystem;
import org.photonvision.PhotonUtils;
import org.photonvision.targeting.PhotonTrackedTarget;

import java.util.function.DoubleSupplier;

public class DriveAndFaceHubCommand extends Command {

    private final DriveSubsystem driveSubsystem;
    private final ShooterSubsystem shooterSubsystem;
    private final LocalizationSubsystem localizationSubsystem;
    
    private final DoubleSupplier translationXSupplier;
    private final DoubleSupplier translationYSupplier;
    // Sürücünün kendi etrafında dönme isteğini de alıyoruz (Hedefe kilitli değilken manuel dönebilmek için)
    private final DoubleSupplier rotationSupplier; 

    // Dönüş PID'leri
    private final PIDController odometryRotPID;
    private final PIDController visionRotPID;

    private final double MAX_ROTATION_SPEED = 3.0; 
    
    // --- AYARLANABİLİR SAHA SABİTLERİ ---
    private final double ALLIANCE_ZONE_RADIUS_METERS = 7.0; // Hub'a 7 metreden uzaksak nişan alma!
    private final double HUB_TARGET_HEIGHT_METERS = 2.03; // Hub/Speaker AprilTag yüksekliği (Sahaya göre güncelleyin)

    // İttifak rengine göre Hub AprilTag ID'leri (2024 örnek değerleri, kendi yılınıza göre değiştirin)
    private final int BLUE_HUB_TAG_1 = 7;
    private final int BLUE_HUB_TAG_2 = 8;
    private final int RED_HUB_TAG_1 = 3;
    private final int RED_HUB_TAG_2 = 4;

    public DriveAndFaceHubCommand(
            DriveSubsystem driveSubsystem, 
            ShooterSubsystem shooterSubsystem,
            LocalizationSubsystem localizationSubsystem,
            DoubleSupplier translationXSupplier, 
            DoubleSupplier translationYSupplier,
            DoubleSupplier rotationSupplier) {
            
        this.driveSubsystem = driveSubsystem;
        this.shooterSubsystem = shooterSubsystem;
        this.localizationSubsystem = localizationSubsystem;
        this.translationXSupplier = translationXSupplier;
        this.translationYSupplier = translationYSupplier;
        this.rotationSupplier = rotationSupplier;

        // ODOMETRİ PID (Saha koordinatlarına göre)
        this.odometryRotPID = new PIDController(2.5, 0.0, 0.05); 
        this.odometryRotPID.enableContinuousInput(-Math.PI, Math.PI); 

        // VİZYON PID (Kameranın tam ortasına getirmek için - Sürekli değil çünkü kamera açısı -30 ile +30 arasıdır)
        this.visionRotPID = new PIDController(0.05, 0.0, 0.001); 

        addRequirements(driveSubsystem, localizationSubsystem);
    }

    @Override
    public void initialize() {
        odometryRotPID.reset(); 
        visionRotPID.reset();
    }

    @Override
    public void execute() {
        // 1. Sürücü Hızları
        double xSpeed = MathUtil.applyDeadband(translationXSupplier.getAsDouble(), 0.05);
        double ySpeed = MathUtil.applyDeadband(translationYSupplier.getAsDouble(), 0.05);
        double manualRot = MathUtil.applyDeadband(rotationSupplier.getAsDouble(), 0.05);
        double finalRotSpeed = manualRot; // Varsayılan olarak sürücünün manuel dönüşünü kullan
        
        double finalDistanceToHub = 0.0;
        boolean isAimed = false;

        Pose2d robotPos = driveSubsystem.getPose();
        Translation2d hubPos = shooterSubsystem.getTargetHubLocation();
        
        // Odometri üzerinden Hub'a olan kaba mesafe
        double odometryDistance = robotPos.getTranslation().getDistance(hubPos);

        // 2. ALLIANCE ZONE KONTROLÜ (Sadece 7 metreden yakınsak hedefleme çalışsın)
        if (odometryDistance <= ALLIANCE_ZONE_RADIUS_METERS) {
            
            // 3. VİZYON KONTROLÜ (Kamera Hub Tag'lerini görüyor mu?)
            var visionResult = localizationSubsystem.getLatestResultCam2(); // İleri bakan kamera
            PhotonTrackedTarget validHubTarget = getValidHubTarget(visionResult);

            if (validHubTarget != null) {
                // ==========================================================
                // A) KAMERA HEDEFİ GÖRÜYOR (EN HASSAS YÖNTEM)
                // ==========================================================
                
                // VİZYON İLE AÇI AYARI (Kamera Yaw değerini 0 yapmaya çalışıyoruz)
                double yawError = validHubTarget.getYaw();
                double pidOutput = visionRotPID.calculate(yawError, 0.0);
                
                // Eğer hedef sağdaysa (pozitif yaw), sağa dönmeliyiz (Swerve kinematiğinize göre buradaki işareti eksi yapmanız gerekebilir)
                finalRotSpeed = MathUtil.clamp(-pidOutput, -MAX_ROTATION_SPEED, MAX_ROTATION_SPEED);

                // VİZYON İLE MESAFE HESAPLAMA (Trigonometri ile milimetrik mesafe)
                finalDistanceToHub = PhotonUtils.calculateDistanceToTargetMeters(
                    CameraConstants.kCam2Height, 
                    HUB_TARGET_HEIGHT_METERS, 
                    CameraConstants.kCam2Pitch, 
                    Math.toRadians(validHubTarget.getPitch())
                );
                
                isAimed = Math.abs(yawError) < 2.0; // 2 dereceden az hata varsa "nişan alındı"
                SmartDashboard.putString("Aim Status", "VİZYON KİLİTLİ");
                
            } else {
                // ==========================================================
                // B) KAMERA GÖRMÜYOR, ODOMETRİ KULLAN (YEDEK SİSTEM)
                // ==========================================================
                double targetAngleRadians = Math.atan2(
                    hubPos.getY() - robotPos.getY(), 
                    hubPos.getX() - robotPos.getX()
                );

                double currentAngleRadians = robotPos.getRotation().getRadians();
                double pidOutput = odometryRotPID.calculate(currentAngleRadians, targetAngleRadians);
                finalRotSpeed = MathUtil.clamp(pidOutput, -MAX_ROTATION_SPEED, MAX_ROTATION_SPEED);

                // Kamera görmediği için odometriden gelen mesafeyi kabul ediyoruz
                finalDistanceToHub = odometryDistance;
                
                isAimed = Math.abs(currentAngleRadians - targetAngleRadians) < Math.toRadians(3.0);
                SmartDashboard.putString("Aim Status", "ODOMETRİ TAKİBİ");
            }

            // --- SHOOTER'A MESAFEYİ GÖNDER ---
            // Bu komut çalıştığı sürece Shooter'a güncel (ve filtrelenmiş) mesafeyi iletiyoruz.
            shooterSubsystem.prepareToShootFromDistance(finalDistanceToHub);

        } else {
            // Zone dışındayız, sadece sürücü kontrolünde sür.
            SmartDashboard.putString("Aim Status", "ZONE DIŞI (PASİF)");
        }

        // 4. Şaseyi Sür
        //driveSubsystem.drive(xSpeed, ySpeed, finalRotSpeed, true, false);

        // Debug için bilgileri yazdır
        SmartDashboard.putNumber("Aim/Distance To Hub", finalDistanceToHub);
        SmartDashboard.putBoolean("Aim/Is Aimed", isAimed);
    }

    /**
     * Kameranın gördüğü Tag'ler arasında bizim ilgilendiğimiz Hub Tag'i var mı diye kontrol eder.
     */
    private PhotonTrackedTarget getValidHubTarget(org.photonvision.targeting.PhotonPipelineResult result) {
        if (!result.hasTargets()) return null;

        var alliance = DriverStation.getAlliance();
        boolean isRed = alliance.isPresent() && alliance.get() == DriverStation.Alliance.Red;

        int expectedTag1 = isRed ? RED_HUB_TAG_1 : BLUE_HUB_TAG_1;
        int expectedTag2 = isRed ? RED_HUB_TAG_2 : BLUE_HUB_TAG_2;

        for (PhotonTrackedTarget target : result.getTargets()) {
            if (target.getFiducialId() == expectedTag1 || target.getFiducialId() == expectedTag2) {
                return target; // Doğru Tag bulundu!
            }
        }
        return null;
    }

    @Override
    public void end(boolean interrupted) {
        driveSubsystem.drive(0, 0, 0, true, false);
    }

    @Override
    public boolean isFinished() {
        return false; 
    }
}