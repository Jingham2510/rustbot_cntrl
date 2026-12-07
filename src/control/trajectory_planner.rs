///Generates xyz trajectories for tests
use anyhow::bail;
use scirs2_signal::RootLocusResult;
use std::f64::consts::PI;
use std::fs::File;
use std::io::{BufRead, stdin};
use std::{fs, io};
use crate::units::{self, Euler, Point, Quaternion, quart_euler_diff, quart_to_euler};

///The trajectories that have been implemented
const IMPL_TRAJS: [&str; 7] = [
    "line",
    "circle",
    "slidedown",
    "dline",
    "wiggle",
    "depthcomp",
    "custom",
];

//Default height at which the tool sits just on top of the terrain
const DEFAULT_Z : f64 = 65.0;

///Generates a trajectory bsaed on string input from user
pub fn traj_gen(traj: &str) -> Result<(Vec<Point>, Option<Vec<Quaternion>>), anyhow::Error> {
    //Define the trajcetory - it will be of unknown size so have to store on the heap
    let mut trajectory: Vec<Point> = Vec::new();
    let mut rotation : Vec<Quaternion> = Vec::new();

    match traj.to_lowercase().as_str() {
        //Line trajectory
        "line" => {

            let offset = 0.0;

            //Define all the starting points etc
            let line_x = 600.0;
            let line_z = DEFAULT_Z;
            let start_y = 1900.0;
            let end_y = 2000.0;
            let start_pos = [line_x, start_y + offset, line_z];
            let end_pos = [line_x, end_y + offset, line_z];

            trajectory = vec![start_pos.into(), end_pos.into()];
        }

        //Backwards line
        "bline" =>{
            //Define all the starting points etc
            let line_x = 600.0;
            let line_z = DEFAULT_Z;
            let start_y = 1800.0;
            let end_y = 1900.0;
            let start_pos = [line_x, start_y, line_z];
            let end_pos = [line_x, end_y, line_z];

            trajectory = vec![end_pos.into(), start_pos.into()];
        }

        //Straight line trajectory - discretised into multiple points
        "dline" => {
            //Define all the starting points etc
            let line_x = 500.0;
            let line_z = DEFAULT_Z;
            let start_y = 1800.0;
            let end_y = 2200.0;
            let start_pos = [line_x, start_y, line_z];
            let end_pos = [line_x, end_y, line_z];

            let num_of_points = 1000;

            let dist_per_pnt = (end_y - start_y) / num_of_points as f64;

            trajectory = vec![start_pos.into()];

            //Add all the middle points
            for i in 1..num_of_points {
                trajectory.push(Point::from([line_x, start_y + (i as f64 * dist_per_pnt), DEFAULT_Z]));
            }

            trajectory.push(end_pos.into());
        }

        //A circular trajectory
        "circle" => {
            //Define all characteristics of the circle
            let centre = (400.0, 2160.0, DEFAULT_Z);
            //Number of times the circle goes round
            let loops = 1;
            //"size" of circle
            let radius = 350.0;

            //Create the circle trajectory
            for i in 1..(360 * loops) {
                trajectory.push(Point::from([
                    centre.0 + ((i as f64 * (PI / 180.0)).sin() * radius),
                    centre.1 + ((i as f64 * (PI / 180.0)).cos() * radius),
                    centre.2,
                ]));
            }
        }

        //A circular trajectory
        "spiral" => {
            //Define all characteristics of the circle
            let centre = (400.0, 2000.0, DEFAULT_Z);
            //Number of times the circle goes round
            let loops = 1;

            //"size" of circle
            let start_r = 100.0;
            let stop_r = 300.0;

            let mut curr_r = start_r;

            //Create the circle trajectory
            for i in 1..(360 * loops) {
                trajectory.push(Point::from([
                    centre.0 + ((i as f64 * (PI / 180.0)).sin() * curr_r),
                    centre.1 + ((i as f64 * (PI / 180.0)).cos() * curr_r),
                    centre.2,
                ]));

                if start_r <= stop_r {
                    curr_r = start_r + ((stop_r - start_r).abs() * (i / (360 * loops)) as f64);
                } else {
                    curr_r = start_r - ((stop_r - start_r).abs() * (i / (360 * loops)) as f64);
                }
            }
        }

        //A straight line that descends in height (i.e. slides down)
        "slidedown" => {
            let line_x = 262.0;
            let start_z = DEFAULT_Z;
            let end_z = start_z - 50.0;
            let start_y = 1650.0;
            let end_y = 2100.0;
            let start_pos = [line_x, start_y, start_z];
            let end_pos = [line_x, end_y, end_z];

            //Ensure the trajectory starts in the right position
            trajectory = vec![start_pos.into(), end_pos.into()];
        }

        //Three straight lines with different depths
        "depthcomp" => {
            let start_x = 150.0;
            let start_z = DEFAULT_Z - 5.00;

            let start_y = 1780.0;
            let end_y = 2310.0;
            let pnts_per_line = 5;
            let step = (end_y - start_y) / pnts_per_line as f64;

            let no_of_lines = 3;
            let line_sep = 200.0;
            let depth_sep = 25.0;

            for i in 0..no_of_lines {
                for j in 0..=pnts_per_line {
                    trajectory.push(Point::from([
                        start_x + (i as f64 * line_sep),
                        (start_y + (step * j as f64)),
                        start_z - (i as f64 * depth_sep),
                    ]));
                }

                //Go home to not disturb the other lines
                trajectory.push(Point::from([start_x + (i as f64 * line_sep), start_y, DEFAULT_Z + 50.0]))
            }
        }

        //Small vibrational movements
        "wiggle" => {
            const WIGGLE_MOVE: f64 = 0.25;

            let start_x = 200.0;
            let start_y = 2160.0;

            //NORMALLY 300
            for i in 1..300 {
                if i % 2 == 0 {
                    trajectory.push(Point::from([start_x + WIGGLE_MOVE, start_y, DEFAULT_Z]));
                }
                if i % 3 == 0 {
                    trajectory.push(Point::from([start_x, start_y, DEFAULT_Z]));
                }
                if i % 4 == 0 {
                    trajectory.push(Point::from([start_x - WIGGLE_MOVE, start_y, DEFAULT_Z]));
                }
                if i % 5 == 0 {
                    trajectory.push(Point::from([start_x, start_y + WIGGLE_MOVE, DEFAULT_Z]));
                }
                if i % 6 == 0 {
                    trajectory.push(Point::from([start_x, start_y - WIGGLE_MOVE, DEFAULT_Z]));
                }
            }
        }

        "pushdown" =>{
            //Define all the starting points etc
            let line_x = 500.0;
            let line_y = 1900.0;

            let start_z = DEFAULT_Z;
            let end_z = start_z - 80.0;

            let start_pos = [line_x, line_y, start_z];
            let end_pos = [line_x, line_y, end_z];

            trajectory = vec![start_pos.into(), end_pos.into()];
        }

        //Trajectory that hovers above the entire terrain to map out the whole thing
        "map" =>{

            trajectory = vec![Point::from([25.37, 1786.00, DEFAULT_Z]), Point::from([25.33, 2554.89, DEFAULT_Z]), Point::from([387.91, 2554.93, DEFAULT_Z]), Point::from([387.93, 1814.03, DEFAULT_Z]), Point::from([785.68, 1819.25, DEFAULT_Z]), Point::from([85.64, 2504.83, DEFAULT_Z])]


        }


        //Draw a trajectory from a custom file
        "custom" => {
            if let Some((traj, rot)) = cust_traj_handler() {
                trajectory = traj;
                rotation = rot.unwrap();
            } else {
                bail!("Trajectory not selected!")
            }
        }

        _ => {
            //Dont provide a trajectory
            println!("Unknown trajectory");
            println!("Available trajectories:");
            for traj in IMPL_TRAJS {
                println!("\t {traj}");
            }
            anyhow::bail!("Invalid Trajectory");
        }
    }

    if rotation.is_empty(){
        Ok((trajectory, None))
    }else{
        Ok((trajectory, Some(rotation)))
    }

}

///Reads a custom trajectory file and creates the xyz vector
fn cust_traj_handler() -> Option<(Vec<Point>, Option<Vec<Quaternion>>)> {
    //Stored within the local directory for the project! (updated manually with custom trajectories)
    const CUST_TRAJ_LOC: &str = "./cust_trajs/";

    let mut dir_list = Vec::new();

    //Generate a list of the trajectories available in the pre-determined location -
    //shouldn't crash unless file doesn't exist - at which point custom trajectories wont exist anyways
    for file in fs::read_dir(CUST_TRAJ_LOC).unwrap() {
        //Really really gross unwrapping and type changing...
        dir_list.push(
            file.unwrap()
                .path()
                .file_stem()
                .unwrap()
                .to_str()
                .unwrap()
                .to_lowercase(),
        );
    }

    println!("Available custom trajectories:");
    //Display all the trajectories (inefficient - but doing in one loop is tricky)
    for filestem in dir_list.iter() {
        //Print the file and add it to the vector
        println!("\t {:?}", filestem);
    }

    //Print the list of possible trajectories

    println!("Enter the chosen trajectory:");

    //Get user input
    let mut user_inp = String::new();
    stdin()
        .read_line(&mut user_inp)
        .expect("Failed to read line");

    //Attempt to match to a trajectory in the directory
    if let Ok(file) = File::open(format!("{}{}.traj", CUST_TRAJ_LOC, user_inp.trim())) {
        //Create an empty vector
        let mut traj: Vec<Point> = vec![];
        let mut rot : Vec<Quaternion> = vec![];

        //Extract each line containing the trajectory info
        let mut traj_str = String::new();

        for line in io::BufReader::new(file).lines() {

            traj_str = line.unwrap();        

            //Parse each trajectory coordinate via comma
            let mut split_traj : Vec<&str> = traj_str.split(",").collect();

            let split_traj : Vec<String> = split_traj.iter().map(|str| {
                str.replace(&['(', ')'][..], "")
            }).collect();

            
    
            //Vectoried parsing into floats
            let x : f64 = split_traj[0].parse().unwrap();
            let y : f64 = split_traj[1].parse().unwrap();
            let z : f64 = split_traj[2].parse().unwrap();

            //Place new point in trajectory  
            traj.push(Point::from([x, y, z]));


            //If the trajectory contains a rotational component
            if split_traj.len() == 7{
                let w : f64 = split_traj[3].parse().unwrap();
                let x : f64 = split_traj[4].parse().unwrap();
                let y : f64 = split_traj[5].parse().unwrap();
                let z : f64 = split_traj[6].parse().unwrap();

                rot.push(Quaternion::from([w, x, y, z]))

            }
        
        }

        if rot.is_empty(){
            Option::from((traj, None))
        }else{
            Option::from((traj, Some(rot)))
        }


    } else {
        println!("Custom trajectory not found!");
        None
    }
}



///Calculate the orthogonal speeds of the axis to achieve a desired trajectory
pub fn calc_xyz_timing(traj: &mut [Point], desired_speed : f64) -> Vec<(f64, [f64;3])>{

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

        (time, speeds)

    }).collect()

}


///Convert a slice of quaternions into linear rotational speeds
pub fn calc_wxyz_timing(rots: &mut [Quaternion], desired_rot_speed : f64) -> Vec<(f64, [f64;3])>{

    const EPS: f64 = 1e-9;

    rots.windows(2)
        .map(|pair| {
            let d = quart_euler_diff(pair[0], pair[1]);
            let diff = [d.roll, d.pitch, d.yaw];

            // Largest single-axis change decides how long the segment takes
            let max_diff = diff.iter().fold(0.0_f64, |m, v| m.max(v.abs()));

            if max_diff < EPS || desired_rot_speed.abs() < EPS {
                // No rotation (or no speed): zero-time, zero-speed segment
                return (0.0, [0.0; 3]);
            }

            let duration = max_diff / desired_rot_speed.abs();
            let speeds = [diff[0] / duration, diff[1] / duration, diff[2] / duration];

            (duration, speeds)
        })
        .collect()
}