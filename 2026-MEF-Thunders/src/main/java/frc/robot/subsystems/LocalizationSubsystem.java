package frc.robot.subsystems;

import edu.wpi.first.apriltag.AprilTagFieldLayout;
import edu.wpi.first.apriltag.AprilTagFields;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.wpilibj.smartdashboard.Field2d;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants.CameraConstants;
import org.photonvision.EstimatedRobotPose;
import org.photonvision.PhotonCamera;
import org.photonvision.PhotonPoseEstimator;
import org.photonvision.PhotonPoseEstimator.PoseStrategy;
import org.photonvision.targeting.PhotonPipelineResult;
import org.photonvision.targeting.PhotonTrackedTarget;
import edu.wpi.first.wpilibj.DriverStation;

import java.util.ArrayList;
import java.util.List;
import java.util.Optional;

public class LocalizationSubsystem extends SubsystemBase {
    private final PhotonCamera camera1;
    private final PhotonCamera camera2;
    private final PhotonPoseEstimator poseEstimator1;
    private final PhotonPoseEstimator poseEstimator2;
    private AprilTagFieldLayout fieldLayout;

    // Sadece kameraların nereyi gördüğünü debug etmek için ekstra Field2d objeleri
    private final Field2d visionField = new Field2d();

    public LocalizationSubsystem() {
        camera1 = new PhotonCamera(CameraConstants.kCamera1Name);
        camera2 = new PhotonCamera(CameraConstants.kCamera2Name);

        try {
            // 2024 veya 2025 sahası için güncelleyebilirsiniz.
            fieldLayout = AprilTagFieldLayout.loadFromResource(AprilTagFields.kDefaultField.m_resourceFile);
        } catch (Exception e) {
            System.err.println("Saha haritası yüklenemedi! Odomteri güncellenmeyecek.");
        }

        // Multi-Tag PnP kullanarak çok daha hassas konumlandırma yapıyoruz
        poseEstimator1 = new PhotonPoseEstimator(fieldLayout, PoseStrategy.MULTI_TAG_PNP_ON_COPROCESSOR, CameraConstants.kCamera1RobotToCam);
        poseEstimator2 = new PhotonPoseEstimator(fieldLayout, PoseStrategy.MULTI_TAG_PNP_ON_COPROCESSOR, CameraConstants.kCamera2RobotToCam);

        // Shuffleboard'da sadece vision'un robotu nerede sandığını görmek için
        SmartDashboard.putData("Vision Only Field", visionField);
    }

    public Optional<EstimatedRobotPose> getEstimatedGlobalPoseCam1(Pose2d prevEstimatedRobotPose) {
        if (poseEstimator1 == null) return Optional.empty();
        
        var result = camera1.getLatestResult();
        if (!result.hasTargets()) return Optional.empty();

        // FİLTRE 1: Sadece tek tag görüyorsa ve belirsizlik (ambiguity) yüksekse, bu veriyi çöpe at!
        // FİLTRE 1: Tek Tag için %60 Eminlik (0.4 Ambiguity) Sınırı
        if (result.getTargets().size() == 1) {
            double ambiguity = result.getBestTarget().getPoseAmbiguity();
            // Belirsizlik 0.4'ten büyükse (yani %60'tan az eminsen) veya -1 (hata) ise reddet!
            if (ambiguity > 0.4 || ambiguity == -1.0) {
                return Optional.empty(); 
            }
        }

        poseEstimator1.setReferencePose(prevEstimatedRobotPose);
        Optional<EstimatedRobotPose> estPose = poseEstimator1.update(result);

        // FİLTRE 2: Z Ekseni (Yükseklik) Filtresi
        // Eğer sistem robotun havada uçtuğunu (örn: Z > 0.5 metre) veya yerin dibine girdiğini sanıyorsa reddet.
        if (estPose.isPresent()) {
            double zHeight = estPose.get().estimatedPose.getZ();
            if (Math.abs(zHeight) > 0.5) { // Yarım metreden fazla hata varsa saçmalamıştır
                return Optional.empty();
            }
        }

        return estPose;
    }

    public Optional<EstimatedRobotPose> getEstimatedGlobalPoseCam2(Pose2d prevEstimatedRobotPose) {
        if (poseEstimator2 == null) return Optional.empty();
        
        var result = camera2.getLatestResult();
        if (!result.hasTargets()) return Optional.empty();

        // FİLTRE 1: Tek Tag için %60 Eminlik (0.4 Ambiguity) Sınırı
        if (result.getTargets().size() == 1) {
            double ambiguity = result.getBestTarget().getPoseAmbiguity();
            // Belirsizlik 0.4'ten büyükse (yani %60'tan az eminsen) veya -1 (hata) ise reddet!
            if (ambiguity > 0.4 || ambiguity == -1.0) {
                return Optional.empty(); 
            }
        }

        poseEstimator2.setReferencePose(prevEstimatedRobotPose);
        Optional<EstimatedRobotPose> estPose = poseEstimator2.update(result);

        // FİLTRE 2: Z Ekseni (Yükseklik) Filtresi
        if (estPose.isPresent()) {
            double zHeight = estPose.get().estimatedPose.getZ();
            if (Math.abs(zHeight) > 0.5) { 
                return Optional.empty();
            }
        }

        return estPose;
    }

    // Hizalama (Align) komutları için iki kameranın sonuçlarını birleştiren veya ana kamerayı dönen metot
    public PhotonPipelineResult getLatestResultCam1() {
        return camera1.getLatestResult(); 
    }

    public PhotonPipelineResult getLatestResultCam2() {
        return camera2.getLatestResult();
    }

    // Taret vb. sistemlerin sahadaki tag ID'lerini çekmesi için (Eski PhotonCameraSystem metodu)
    public List<Integer> getTrackedTargetsIDs() {
        List<Integer> ids = new ArrayList<>();
        var result1 = camera1.getLatestResult();
        var result2 = camera2.getLatestResult();

        if (result1.hasTargets()) {
            for (PhotonTrackedTarget target : result1.getTargets()) {
                if (!ids.contains(target.getFiducialId())) ids.add(target.getFiducialId());
            }
        }
        if (result2.hasTargets()) {
            for (PhotonTrackedTarget target : result2.getTargets()) {
                if (!ids.contains(target.getFiducialId())) ids.add(target.getFiducialId());
            }
        }
        return ids;
    }

    @Override
    public void periodic() {
        // İttifak rengine göre sahanın Orijin noktasını (0,0) ayarla
        var alliance = DriverStation.getAlliance();
        if (alliance.isPresent()) {
            if (alliance.get() == DriverStation.Alliance.Blue) {
                fieldLayout.setOrigin(AprilTagFieldLayout.OriginPosition.kRedAllianceWallRightSide);
            } else {
                fieldLayout.setOrigin(AprilTagFieldLayout.OriginPosition.kBlueAllianceWallRightSide);
            }
        }

        // Shuffleboard debug güncellemeleri
        Optional<EstimatedRobotPose> est1 = poseEstimator1.update(camera1.getLatestResult());
        Optional<EstimatedRobotPose> est2 = poseEstimator2.update(camera2.getLatestResult());
        
        if (est1.isPresent()) {
            visionField.setRobotPose(est1.get().estimatedPose.toPose2d());
        } else if (est2.isPresent()) {
            visionField.setRobotPose(est2.get().estimatedPose.toPose2d());
        }
    }
}
