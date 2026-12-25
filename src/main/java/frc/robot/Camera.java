package frc.robot;

import org.photonvision.PhotonCamera;
import org.photonvision.PhotonPoseEstimator;

import edu.wpi.first.apriltag.AprilTagFieldLayout;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.geometry.Transform3d;
import edu.wpi.first.math.geometry.Translation3d;
import edu.wpi.first.math.util.Units;

public class Camera {
    
    private static int count;

    private String name;
    private Transform3d position;
    private PhotonCamera cameraObject;
    private PhotonPoseEstimator poseEstimator;

    public Camera(String name, Transform3d position, AprilTagFieldLayout field){
        this.name = name;
        this.position = position;
        count++;

        this.cameraObject = new PhotonCamera(name);
        this.poseEstimator = new PhotonPoseEstimator(field, position);
    }

    //BEWARE THAT ALL OF THESE ARE ROBOT COORDINATE SPACES, SO ALL ROTATIONS ARE POSITIVE CLOCKWISE WHEN LOOKING TOWARDS THEIR RESPECTIVE AXES
    public Camera(String name, double front, double left, double up, double roll, double pitch, double yaw, AprilTagFieldLayout field){
        this.name = name;
        this.position = new Transform3d(new Translation3d(front, left, up), new Rotation3d(Units.degreesToRadians(roll), Units.degreesToRadians(pitch), Units.degreesToRadians(yaw)));
        count++;

        this.cameraObject = new PhotonCamera(name);
        this.poseEstimator = new PhotonPoseEstimator(field, position);
    }

    public String getName(){
        return name;
    }

    public Transform3d getPosition(){
        return position;
    }

    public PhotonCamera getCameraObject(){
        return cameraObject;
    }

    public PhotonPoseEstimator getPoseEstimator(){
        return poseEstimator;
    }

    public static int getCameraCount(){
        return count;
    }

}
