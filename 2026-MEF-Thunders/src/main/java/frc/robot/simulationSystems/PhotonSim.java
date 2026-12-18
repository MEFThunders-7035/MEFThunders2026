package frc.robot.simulationSystems;

import edu.wpi.first.apriltag.AprilTagFieldLayout;
import edu.wpi.first.apriltag.AprilTagFields;
import edu.wpi.first.math.geometry.Pose2d;
import frc.robot.Constants.CameraConstants; // DÜZELTME 1: Yeni import
import org.photonvision.PhotonCamera;
import org.photonvision.simulation.PhotonCameraSim;
import org.photonvision.simulation.VisionSystemSim;

public class PhotonSim {
  private static PhotonCameraSim cameraSim1;
  private static VisionSystemSim visionSim;

  public static void setupSim() {
    // DÜZELTME 2: PhotonCameraSystem silindiği için kamerayı doğrudan burada çağırıyoruz
    PhotonCamera cam1 = new PhotonCamera(CameraConstants.kCamera1Name);
    cameraSim1 = new PhotonCameraSim(cam1);
    
    // Vizyon sistemi için genel bir isim veriyoruz
    visionSim = new VisionSystemSim("VisionSystem");
    
    // DÜZELTME 3: PiCamera yerine yeni kCamera1RobotToCam sabitini kullanıyoruz
    visionSim.addCamera(cameraSim1, CameraConstants.kCamera1RobotToCam);
    
    // 2026 REBUILT sahasını simülasyona yüklüyoruz
    visionSim.addAprilTags(AprilTagFieldLayout.loadField(AprilTagFields.k2026RebuiltAndymark));
  }

  public static void update(Pose2d robotPose) {
    if (visionSim == null) return;
    visionSim.update(robotPose);
  }

  public static PhotonCameraSim getCameraSim() {
    return cameraSim1;
  }

  public static void moveCameraSim(Pose2d pose) {
    visionSim.update(pose);
  }
}