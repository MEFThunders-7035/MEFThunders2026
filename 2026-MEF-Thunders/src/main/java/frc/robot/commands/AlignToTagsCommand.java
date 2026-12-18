package frc.robot.commands;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.subsystems.DriveSubsystem;
import frc.robot.subsystems.LocalizationSubsystem;
import java.util.function.DoubleSupplier;
import org.photonvision.targeting.PhotonTrackedTarget;

public class AlignToTagsCommand extends Command {
    private final DriveSubsystem drive;
    private final LocalizationSubsystem vision;
    private final DoubleSupplier xSupplier; 
    private final DoubleSupplier ySupplier; 
    private final boolean enableDistanceControl; 

    private final PIDController rotPID = new PIDController(0.02, 0.0, 0.002); 
    private final PIDController distancePID = new PIDController(0.6, 0.0, 0.0);

    private final double TARGET_DISTANCE_METERS = 2.0; 

    public AlignToTagsCommand(DriveSubsystem drive, LocalizationSubsystem vision, 
                              DoubleSupplier xSupplier, DoubleSupplier ySupplier,
                              boolean enableDistanceControl) {
        this.drive = drive;
        this.vision = vision;
        this.xSupplier = xSupplier;
        this.ySupplier = ySupplier;
        this.enableDistanceControl = enableDistanceControl;
        
        addRequirements(drive);
    }

    @Override
    public void execute() {
        double xSpeed = MathUtil.applyDeadband(xSupplier.getAsDouble(), 0.05);
        double ySpeed = MathUtil.applyDeadband(ySupplier.getAsDouble(), 0.05);
        double rotSpeed = 0.0;

        // İki kameranın da verilerini alıyoruz
        var result1 = vision.getLatestResultCam1(); 
        var result2 = vision.getLatestResultCam2();
        
        double totalYaw = 0.0;
        double totalDist = 0.0;
        int validTagCount = 0;

        // --- 1. KAMERA (Sola 32 derece dönük) ---
        if (result1 != null && result1.hasTargets()) {
            for (PhotonTrackedTarget target : result1.getTargets()) {
                int id = target.getFiducialId();
                if (id == 9 || id == 10) { // Skor hedefleri
                    // Kamera sola baktığı için, hedefin açısına +32 ekleyerek robota göre açıyı buluyoruz
                    totalYaw += (target.getYaw() + 32.0);
                    totalDist += target.getBestCameraToTarget().getX();
                    validTagCount++;
                }
            }
        }

        // --- 2. KAMERA (Sağa 32 derece dönük) ---
        if (result2 != null && result2.hasTargets()) {
            for (PhotonTrackedTarget target : result2.getTargets()) {
                int id = target.getFiducialId();
                if (id == 9 || id == 10) { // Skor hedefleri
                    // Kamera sağa baktığı için, hedefin açısına -32 ekleyerek robota göre açıyı buluyoruz
                    totalYaw += (target.getYaw() - 32.0);
                    totalDist += target.getBestCameraToTarget().getX();
                    validTagCount++;
                }
            }
        }

        // Eğer hedeflerden en az biri (herhangi bir kamerada) bulunduysa hizalan
        if (validTagCount > 0) {
            double averageYaw = totalYaw / validTagCount;
            double averageDist = totalDist / validTagCount;
            
            // --- 1. DÖNÜŞ (ROTATION) KONTROLÜ ---
            if (Math.abs(averageYaw) > 1.0) {
                double pidCalculatedRot = rotPID.calculate(averageYaw, 0); 
                rotSpeed = MathUtil.clamp(pidCalculatedRot, -0.3, 0.3); 
            }

            // --- 2. MESAFE (TRANSLATION X) KONTROLÜ ---
            if (enableDistanceControl && averageDist > 0) {
                edu.wpi.first.wpilibj.smartdashboard.SmartDashboard.putNumber("Tag Ortalama Mesafe", averageDist);

                if (Math.abs(averageDist - TARGET_DISTANCE_METERS) > 0.05) { 
                    double pidCalculatedDist = distancePID.calculate(averageDist, TARGET_DISTANCE_METERS);
                    xSpeed = MathUtil.clamp(-pidCalculatedDist, -0.5, 0.5); 
                }
            }
        }

        // Otonom hizalama yaparken yönler robota göre (Robot-Relative) olmak zorundadır.
        drive.driveRobot(xSpeed, ySpeed, rotSpeed, false, true);
    }

    @Override
    public void end(boolean interrupted) {
        drive.driveRobot(0, 0, 0, false, true);
    }
}