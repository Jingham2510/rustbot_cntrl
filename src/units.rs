//! A collection of standard units used in the control process
//!Implementations/Calculations taken from: https://danceswithcode.net/engineeringnotes/quaternions/quaternions.html
use std::{fmt, ops::Sub};

#[derive(Clone, Copy)]
pub struct Point{
    pub x: f64,
    pub y: f64,
    pub z: f64
}


impl Point{
    ///Get the xyz distance between a point as a vector point
    pub fn diff(self, p2 : Point) -> Point{
        Point { x: p2.x - self.x, y:  p2.y -self.y , z: p2.z - self.z}
    }

    ///Calculate the xyz euclidean magnitude
    pub fn eucl_magnitude(&self) -> f64{
        (self.x.powi(2) + self.y.powi(2) + self.z.powi(2)).sqrt()
    }
}

impl From<[f64; 3]> for Point {
    ///Create a quaternion from an array
    fn from(value: [f64; 3]) -> Self {
        Point {
            x: value[0],
            y: value[1],
            z: value[2],
        }
    }
}


impl fmt::Debug for Point {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "({},{},{})", self.x, self.y, self.z)
    }
}

///The quaternion structure
#[derive(Clone, Copy)]
pub struct Quaternion {
    ///Real value
    pub w: f64,
    ///x
    pub x: f64,
    ///y
    pub y: f64,
    ///z
    pub z: f64,
}

impl Quaternion {
    ///Print out the quaternion in human-readable format
    pub fn print(&self) {
        println!("X: {}, Y: {}, Z: {}, W: {}", self.x, self.y, self.z, self.w);
    }

    ///Calculate the conjugate
    pub fn conjugate(self) -> Quaternion{
        Quaternion { 
            w:self.w,
            x: -self.x,
            y: -self.y,
            z : -self.z
        }
    }
    ///Multiply a quaternion by another
    pub fn mul(self, rhs : Quaternion) -> Quaternion{
        Quaternion {
            w: self.w * rhs.w - self.x * rhs.x - self.y * rhs.y - self.z * rhs.z,
            x: self.w * rhs.x + self.x * rhs.w + self.y * rhs.z - self.z * rhs.y,
            y: self.w * rhs.y - self.x * rhs.z + self.y * rhs.w + self.z * rhs.x,
            z: self.w * rhs.z + self.x * rhs.y - self.y * rhs.x + self.z * rhs.w,
        }
    }



}

impl From<[f64; 4]> for Quaternion {
    ///Create a quaternion from an array
    fn from(value: [f64; 4]) -> Self {
        Quaternion {
            w: value[0],
            x: value[1],
            y: value[2],
            z: value[3],
        }
    }
}


impl fmt::Debug for Quaternion {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "({},{},{},{})", self.w, self.x, self.y, self.z)
    }
}




///Euler angle
///x - roll, y - pitch, z - yaw,
#[derive(Clone, Copy)]
pub struct Euler {
    ///x
    pub roll: f64,
    ///y
    pub pitch: f64,
    ///z
    pub yaw: f64,
}

///f64 Pi alias
const PI: f64 = std::f64::consts::PI;
const GIMBAL_EPS : f64 = 1e-6;


impl Sub for Euler{
    type Output = Euler;

    fn sub(self, rhs: Self) -> Self::Output {
        Euler{
            roll: self.roll - rhs.roll,
            pitch: self.pitch - rhs.pitch,
            yaw: self.yaw - rhs.yaw
        }
    }
}


///Convert a quaternion to a Euler angle
pub fn quart_to_euler(q: Quaternion) -> Euler {
    let sin_pitch = (2.0 * (q.w * q.y - q.x * q.z)).clamp(-1.0, 1.0);

    if sin_pitch >= 1.0 - GIMBAL_EPS {
        // Positive gimbal lock: roll and yaw are coupled, fix roll = 0
        Euler { yaw: -2.0 * q.x.atan2(q.w), roll: 0.0, pitch: PI / 2.0 }
    } else if sin_pitch <= -1.0 + GIMBAL_EPS {
        // Negative gimbal lock
        Euler { yaw: 2.0 * q.x.atan2(q.w), roll: 0.0, pitch: -PI / 2.0 }
    } else {

        let pitch = sin_pitch.asin();
        let roll = (2.0 * (q.w * q.x + q.y * q.z))
            .atan2(1.0 - 2.0 * (q.x * q.x + q.y * q.y));
        let yaw = (2.0 * (q.w * q.z + q.x * q.y))
            .atan2(1.0 - 2.0 * (q.y * q.y + q.z * q.z));
        Euler { yaw, roll, pitch }
    }
}

///Converts a ZYX euler angle to a quaternion
pub fn euler_to_quart(e: Euler) -> Quaternion {
    let (sin_r, cos_r) = (e.roll / 2.0).sin_cos();
    let (sin_pitch, cos_pitch) = (e.pitch / 2.0).sin_cos();
    let (sin_yaw, cos_yaw) = (e.yaw / 2.0).sin_cos();

    Quaternion {
        w: cos_r * cos_pitch * cos_yaw + sin_r * sin_pitch * sin_yaw,
        x: sin_r * cos_pitch * cos_yaw - cos_r * sin_pitch * sin_yaw,
        y: cos_r * sin_pitch * cos_yaw + sin_r * cos_pitch * sin_yaw,
        z: cos_r * cos_pitch * sin_yaw - sin_r * sin_pitch * cos_yaw,
    }
}

///Rotate q1 via  q2 another quaternion using hamiltonian multiplication
pub fn quart_rotate(q1: Quaternion, q2: Quaternion) -> Quaternion {
    let w = (q1.w * q2.w) - (q1.x * q2.x) - (q1.y * q2.y) - (q1.z * q2.z);
    let x = (q1.w * q2.x) + (q1.x * q2.w) + (q1.y * q2.z) - (q1.z * q2.y);
    let y = (q1.w * q2.y) + (q1.y * q2.w) + (q1.z * q2.x) - (q1.x * q2.z);
    let z = (q1.w * q2.z) + (q1.z * q2.w) + (q1.x * q2.y) - (q1.y * q2.x);

    Quaternion { w, x, y, z }
}




///Rotation between q1 and q2 in the world frame
fn rotation_between_world(q1: Quaternion, q2 :Quaternion) -> Quaternion{
        q2.mul(q1.conjugate())
}

///Calculate the rotation difference between two quaternions - and produce the Euler angle output 
pub fn quart_euler_diff(q1: Quaternion, q2: Quaternion) -> Euler{

    let quat_diff = rotation_between_world(q1, q2);

    quart_to_euler(quat_diff)

}

#[derive(Debug, Clone, Copy)]
pub struct Timing{
    pub duration : f64,
    pub lin_speeds : [f64; 3],
    pub rot_speeds: [f64;3]
}



/// Combine position and orientation into a single set of timing instructions.
/// `traj` and `rots` must be the same length (one pose per waypoint).
pub fn calc_pose_timing(
    traj: &[Point],
    rots: &[Quaternion],
    desired_speed: f64,
    desired_rot_speed: f64,
) -> Vec<Timing> {
    const EPS: f64 = 1e-9;


    //Incase rotations or trajectories aren't defined - 
    if rots.is_empty(){
        return calc_xyz_timing(traj, desired_speed)
    }else if traj.is_empty(){
        return calc_wxyz_timing(rots, desired_rot_speed)
    }


    assert_eq!(traj.len(), rots.len(), "traj and rots must have equal length");


    traj.windows(2)
        .zip(rots.windows(2))
        .map(|(p, r)| {
            // Linear difference and the time it needs on its own
            let lin = p[0].diff(p[1]);
            let lin_diff = [lin.x, -lin.y, lin.z];
            let dist = lin.eucl_magnitude();
            let t_lin = if dist < EPS || desired_speed.abs() < EPS {
                0.0
            } else {
                dist / desired_speed.abs()
            };

            // Rotational difference and the time it needs on its own
            let d = quart_euler_diff(r[0], r[1]);
            let rot_diff = [d.roll.to_degrees(), d.pitch.to_degrees(), d.yaw.to_degrees()];
            let max_rot = rot_diff.iter().fold(0.0_f64, |m, v| m.max(v.abs()));
            let t_rot = if max_rot < EPS || desired_rot_speed.abs() < EPS {
                0.0
            } else {
                max_rot / desired_rot_speed.abs()
            };

            // The slower of the two sets the segment time
            let duration = t_lin.max(t_rot);

            if duration < EPS {
                return Timing { duration: 0.0, lin_speeds: [0.0; 3], rot_speeds: [0.0; 3] };
            }

            // Re-derive every axis speed from the shared duration
            Timing {
                duration,
                lin_speeds: lin_diff.map(|v| v / duration),
                rot_speeds: rot_diff.map(|v| v / duration),
            }
        })
        .collect()
}

///Calculate the orthogonal speeds of the axis to achieve a desired trajectory
pub fn calc_xyz_timing(traj: &[Point], desired_speed : f64) -> Vec<Timing>{

    const EPS : f64 = 1e-9;

    traj.windows(2)
    .map(|pair| {

        let (p1, p2) = (pair[0], pair[1]);

        //Get the difference of the points
        let diff = p1.diff(p2);

        //Get the total distance required to move
        let dist = diff.eucl_magnitude();

        //Calculate the time it will take at the desired speed
        let time = dist/desired_speed;

        //Calculate the speeds
        let speeds = [diff.x/time, diff.y/time, diff.z/time];

        Timing { 
            duration: time, 
            lin_speeds: speeds, 
            rot_speeds: [0.0, 0.0, 0.0]
        }

    }).collect()

}


///Convert a slice of quaternions into linear rotational speeds (in deg/s)
pub fn calc_wxyz_timing(rots: &[Quaternion], desired_rot_speed : f64) -> Vec<Timing>{

    const EPS: f64 = 1e-9;

    rots.windows(2)
        .map(|pair| {
            
            let d = quart_euler_diff(pair[0], pair[1]);
            let diff = [d.roll.to_degrees(), d.pitch.to_degrees(), d.yaw.to_degrees()];

            // Largest single-axis change decides how long the segment takes
            let max_diff = diff.iter().fold(0.0_f64, |m, v| m.max(v.abs()));

            if max_diff < EPS || desired_rot_speed.abs() < EPS {
                // No rotation (or no speed): zero-time, zero-speed segment
                return Timing { duration: 0.0, lin_speeds: [0.0, 0.0, 0.0], rot_speeds: [0.0, 0.0, 0.0] };
            }

            let duration = max_diff / desired_rot_speed.abs();
            let speeds = [diff[0] / duration, diff[1] / duration, diff[2] / duration];

            Timing { 
            duration, 
            lin_speeds: [0.0, 0.0, 0.0], 
            rot_speeds: speeds
            }

        })
        .collect()
}
