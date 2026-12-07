///A set of functions used to communicate and control the ABB6400 robot
use crate::config::Config;
use crate::control::egm_control::abb_egm::{EgmRobot, EgmSensor};
use crate::control::egm_control::egm_udp::EgmServer;
use crate::control::force_control::controllers::{AdaptiveAdmittanceController, PIDController};
use crate::control::force_control::controllers::PIDWithNNTuner;
use crate::control::force_control::controllers::AdmittanceAndIntegralController;
use crate::control::force_control::force_function_generator::ForceFunctionGenerator;
use crate::control::misc_tools::misc::wait_for_enter;
use crate::control::misc_tools::string_tools;
use crate::control::trajectory_planner;
use crate::networking::tcp_sock;
use crate::{CamSysCntrl, units};
use crate::units::{Point, Quaternion, calc_pose_timing};
use anyhow::bail;
use scirs2_signal::filter::FilterTypeParam;
use scirs2_signal::streaming::StreamingIIR;
use scirs2_signal::streaming::filters::BiquadCoeffs;
use std::fs;
use std::fs::OpenOptions;
use std::io::{prelude::*, stdin};
use std::time::{Duration, SystemTime};

use scirs2_signal::{FilterType, StreamingIIRFilter, butter};


use tokio::sync::watch;
use std::thread;
use std::sync::mpsc;


///The robot controller and state tracker
pub struct AbbRob<'a> {
    ///The TCP socket that the controller is connected to
    socket: tcp_sock::TcpSock,
    ///Indicates if the robot is simulated on the local device
    local: bool,
    ///The current xyz position of the TCP
    pos: [f64; 3],
    ///The current wxyz quaternion orientation of the TCP
    ori: [f64; 4],
    ///The current joint angles
    jnt_angles: [f64; 6],
    ///The currently measured force information
    force: [f64; 6],
    ///State value that indicates if the robot has disconnected
    disconnected: bool,
    ///State value that indicates if the robot is being controlled via force
    force_mode_flag: bool,
    ///The target axis for the force control
    ///0 -> x, 1-> y, 2->z, other -> invalid
    force_axis: usize,
    ///The target force
    force_target: f64,
    ///The current force error (current force - target force)
    force_err: f64,

    ///The filtered force input (from the force target axis)
    filt_force : f64,

    ///Programme setup config
    config: &'a mut Config,
}

///Contains all the relevant test data for when a test starts
struct TestData {
    ///The trajectory of the test
    traj: (Vec<Point>, Option<Vec<Quaternion>>),
    ///The name of the test
    test_name: String,
    ///The filepath to store all test information
    filepath: String,
    ///The file containing the test measured data
    data_filename: String,
    ///The file contianing the test configuration information
    config_filename: String,
}
impl TestData {
    ///Create a test data structure
    fn create_test_data(config_fp: String, forcemode: bool) -> TestData {
        let traj = Self::pick_trajectory(forcemode).unwrap();

        let test_name = Self::get_test_name();

        let filepath = format!("{}/{}", config_fp, test_name.clone());
        let data_filename = format!("{}/data_{}.txt", filepath, test_name.clone());
        let config_filename = format!("{}/conf_{}.txt", filepath, test_name.clone());

        //Create the test data structure
        let t_data = TestData {
            traj,
            test_name: test_name.clone(),
            filepath,
            data_filename,
            config_filename,
        };

        //Create all the directories that the test needs
        fs::create_dir(t_data.filepath.clone()).expect("FAILED TO CREATE NEW DIRECTORY");

        //Create the data file with the csv header
        let mut data_file = OpenOptions::new()
            .append(true)
            .create(true)
            .open(&t_data.data_filename)
            .unwrap();

        data_file.write_all(
            "line_no,timestamp,pos_x,pos_y,pos_z,ori_w,ori_x,ori_y,ori_z,fx,fy,fz,tx,ty,tz,ferr,filt_force\n"
            .as_bytes()).expect("Failed to write csv headers");



        t_data
    }

    ///Lets the user pick a desired trajectory from a set of predetermined trajectories (or an earlier custom made one)
    fn pick_trajectory(_forcemode: bool) -> Result<(Vec<Point>, Option<Vec<Quaternion>>), anyhow::Error> {
        let mut pose;
        //Loop until command given
        loop {
            println!("Specify the trajectory you wish to run");

            //Get user input
            let mut user_inp = String::new();
            stdin()
                .read_line(&mut user_inp)
                .expect("Failed to read line");

            //Check user inout
            let user_inp = user_inp.to_lowercase();
            let user_inp = user_inp.trim();

            pose = trajectory_planner::traj_gen(user_inp);

            if pose.is_ok() {
                return pose;
            } else {
                println!("Invalid trajectory!");
                continue;
            }
        }
    }

    ///Allows the user to determine the name of the test
    fn get_test_name() -> String {
        //Create the filename
        println!("Please provide a test name");

        //Get user input
        let mut user_inp = String::new();
        stdin()
            .read_line(&mut user_inp)
            .expect("Failed to read line");

        //Check if invalid filename characters in string
        let invalid_chars = ["!", "?", ".", " "];

        for char in invalid_chars {
            if user_inp.contains(char) {
                println!("illegal character in input");
                return String::from("default");
            }
        }

        user_inp.trim().to_string()
    }

    ///Create a text file that contains the desired trajectory for the test
    ///Useful for comparing with performed trajectories generated via speed control
    fn store_desired_trajectory(&mut self) {
        //Store the desired trajectory in the filepath
        let traj_fp = format!("{}/des_traj_{}.txt", self.filepath, self.test_name);
        //Store a copy of the desired trajectory
        //Create the config file and save the config info
        let mut file = OpenOptions::new()
            .append(true)
            .create(true)
            .open(traj_fp)
            .unwrap();


        let (xyz, wxyz) = &self.traj;

        if let Some(wxyz) = wxyz{
            for (i, pos) in xyz.iter().enumerate(){
                let line = format!("{:?},{:?}", pos, wxyz[i]);
                writeln!(file, "{}", line).expect("FAILED TO WRITE TRAJ - CLOSING");
            }            
        }else{
            for pos in xyz.iter(){
                let line = format!("{:?},NAN", pos);
                writeln!(file, "{}", line).expect("FAILED TO WRITE TRAJ - CLOSING");
            }  
        }

    }

}

///A list of implemented user commands
pub const IMPL_COMMDS: [&str; 10] = [
    "info",
    "cmds",
    "disconnect",
    "trajectory",
    "force traj",
    "geo test",
    "test",
    "home",
    "req xyz",
    "req ori",
];

///Determines whether to pretransform data before being saved
const TRANSFORM_TO_WORK_SPACE: bool = false;

impl AbbRob<'_> {
    ///Connect to the ABB robot controller
    pub fn create_rob(
        ip: String,
        port: u32,
        config: &'_ mut Config,
    ) -> Result<AbbRob<'_>, anyhow::Error> {
        let mut local = false;

        if ip == "127.0.0.1" {
            local = true;
        }

        //Create the robots socket
        let mut rob_sock = tcp_sock::create_sock(ip, port);
        //Attempt to connect to the robot
        if !rob_sock.connect() {
            //Failed to connect
            bail!("Robot not connected")
        } else {
            let new_rob = AbbRob {
                socket: rob_sock,
                local,
                pos: [f64::NAN;3],
                ori: [f64::NAN;4],
                jnt_angles: [f64::NAN; 6],
                force: [f64::NAN; 6],
                disconnected: false,
                force_mode_flag: false,
                force_axis: 3,
                force_target: 0.0,
                force_err: 0.0,
                filt_force : f64::NAN,
                config,
            };

            Ok(new_rob)
        }
    }

    ///Disconnect from the robot controller
    pub fn disconnect_rob(&mut self) {
        self.socket.req("CLOS").expect("FAILED TO CLOSE SOCKET");
        self.socket.disconnect();
        println!("Disconnected... Moving back to core command handler");
    }

    ///A user command line to control the robot
    pub fn rob_cmd_handler(&mut self) {
        //Loop until valid command given
        loop {
            //Get user input
            let mut user_inp = String::new();
            stdin()
                .read_line(&mut user_inp)
                .expect("Failed to read line");

            //Check user inout
            match user_inp.to_lowercase().trim() {
                "info" => {
                    println!(
                        "Robot controller connected to - {}",
                        self.req_model().unwrap()
                    );
                }
                //Print out the commands in the valid commands list
                "cmds" => {
                    println!("Robot commands:");
                    for cmd in IMPL_COMMDS {
                        println!("\t {cmd}");
                    }
                }
                //Disconnect robot has to be defined for every robot type
                "disconnect" => {
                    self.disconnect_rob();
                    return;
                }

                //Update and print the robots TCP position
                "req xyz" => {
                    self.req_xyz();
                    println!("X:{}, Y:{}, Z:{}", self.pos[0], self.pos[1], self.pos[2]);
                }

                //Update the robots orientatoin
                "req ori" => {
                    self.req_ori();
                }

                //Start a "geo test" - force controlled test
                "geo test" => {
                    self.force_mode_flag = true;

                    println!("Please type the axis wished to be controlled");

                    let mut user_inp = String::new();
                    stdin()
                        .read_line(&mut user_inp)
                        .expect("Failed to read line");

                    match user_inp.to_ascii_lowercase().trim() {
                        "x" => self.force_axis = 0,
                        "y" => self.force_axis = 1,
                        "z" => self.force_axis = 2,
                        _ => {
                            println!("Invalid axis - returning to cmd line");
                            return;
                        }
                    };

                    self.geo_test_regime();
                }

                //Start a force test with only 1 phase
                "force test" => {
                    self.force_mode_flag = true;

                    println!("Please type the axis wished to be controlled");

                    let mut user_inp = String::new();
                    stdin()
                        .read_line(&mut user_inp)
                        .expect("Failed to read line");

                    match user_inp.to_ascii_lowercase().trim() {
                        "x" => self.force_axis = 0,
                        "y" => self.force_axis = 1,
                        "z" => self.force_axis = 2,
                        _ => {
                            println!("Invalid axis - returning to cmd line");
                            return;
                        }
                    };

                    self.force_cntrl_no_phase();
                }




                //Trajectory with no logging
                "dumbtraj" => {
                    self.dumb_trajectory();
                }
                //Trajectory with logging
                "traj" =>{
                    self.speed_trajectory();
                }

                "stiff"=>{
                    self.force_mode_flag = true;
                    self.force_axis = 2;
                    self.stiffness_test();
                }
                "map"=>{
                    self.map_terrain();
                }


                "test" => {
                    println!("No tests at the moment")
                }

                //Send the robot to the pre-defined home position above the sand bed
                "home" => {
                    self.go_home_pos();
                }

                "get force" => {
                    self.req_force();
                    println!("{:?}", self.force);
                }



                _ => println!("Unknown command - see CMDs for list of commands"),
            }
        }
    }

    ///Ping the robot to check that the connection is valid
    pub fn ping(&mut self) {
        let _resp = self.socket.req("ECHO:PING");

        //println!("Ping recieved - {}", s.unwrap());
    }

    ///Request the robot move to specific joint angles
    fn set_joints(&mut self, angs: (f64, f64, f64, f64, f64, f64)) {
        //Check to see if a response was returned
        if let Ok(_resp) = self.socket.req(&format!(
            "STJT:[{},{},{},{},{},{}]",
            angs.0, angs.1, angs.2, angs.3, angs.4, angs.5
        )) {
            //Update the robot info
            //self.update_rob_info();
        } else {
            //Warn the user that the robot didn't respond
            println!("Warning no response! Robot may not have moved");
        }
    }

    ///Move the robot (quickly) to the predefined home position above the sandbed
    fn go_home_pos(&mut self) {
        self.set_speed(150.0);

        self.socket
            .req("HOME:0")
            .expect("Failed to send robot home - panicking!");

        self.set_speed(50.0);

        println!("Home!");
    }

    ///Set the orientation of the robots tcp - error checking done by robot controller
    fn set_ori(&mut self, q: Quaternion) {
        if let Ok(_resp) = self
            .socket
            .req(&format!("STOR:[{}, {}, {}, {}]", q.w, q.x, q.y, q.z))
        {
            println!("Response!");
            //self.update_rob_info();
        } else {
            println!("Warning - no robot response! - Robot might not reorient!");
        }
    }

    ///Set the desired speed of the robot TCP
    fn set_speed(&mut self, speed: f64) {
        if let Ok(resp) = self.socket.req(&format!("STSP:{}", speed)) {
            //Do nothing - no user notification required
            println!("{resp}");
        } else {
            //Warn the user the speed might not have changed
            println!("Danger! No response recieved - unknown robot speed");
        }
    }

    ///Move the tool relative to its own local coordinate system
    ///xyz - how far the tcp will move in each caridnal direction
    fn move_tool(&mut self, xyz: (f64, f64, f64)) {
        if let Ok(_resp) = self
            .socket
            .req(&format!("MVTL:[{},{},{}]", xyz.0, xyz.1, xyz.2))
        {
            self.update_rob_info();
        } else {
            println!("Warning - repsonse not recieved! - Robot may not move")
        }
    }

    ///Set the TCP point within the global coordinate system
    ///xyz - desired position in cartesian coordinates
    fn set_pos(&mut self, pnt: Point) {
        if let Ok(_resp) = self
            .socket
            .req(&format!("MVTO:[{},{},{}]", pnt.x, pnt.y, pnt.z))
        {
            println!("Response!");
            //self.update_rob_info();
        } else {
            println!("Warning - no response - robot may not move");
        }
    }

    ///Set the tcp position and orientation in the global coordinate system
    fn set_pose(&mut self, pnt : Point, rot : Quaternion){

        if let Ok(_resp) = self
                .socket
                .req(&format!("STPS:[{},{},{},{},{},{},{}]", pnt.x, pnt.y, pnt.z, rot.w, rot.x, rot.y, rot.z))
        {
            println!("Response!");
            //self.update_rob_info();
        } else {
            println!("Warning - no response - robot may not move");
        }
    }

    ///A trajectory run that stores no information other than the desired trajectory
    ///Assumes no rotation
    fn dumb_trajectory(&mut self) {
        //Create the test data and the filepaths
        let (points, rots) = TestData::pick_trajectory(false).unwrap();  

        //Start in the home position
        self.go_home_pos();


        if let Some(rots) = rots{
            
            for (i, pnt) in points.iter().enumerate(){
                self.set_pose(*pnt, rots[i])
            }
        }else{
            //For each trajectory point
            for pnt in points {
                //Tell the robot to move to it
                self.set_pos(pnt);
            }
        }


        //Go back home and announce completion
        self.go_home_pos();

        println!("Trajectory complete");
    }


    ///Run a trajectory at a desired speed that also stores the data using EGM
    fn speed_trajectory(&mut self) {
        //Create the test data and the filepaths
        let mut test_data = TestData::create_test_data(self.config.test_fp(), self.force_mode_flag);
        //Store the desired trajectory
        test_data.store_desired_trajectory();

        //Calculate the speed instructions
        let desired_speed = 10.0;
        let desired_rot_speed = 10.0;
        let (traj, rots) = test_data.traj;
        
        let speed_instructions = if let Some(rots) = rots{
            units::calc_pose_timing(&traj, &rots, desired_speed, desired_rot_speed)

        }else{  
            units::calc_xyz_timing(&traj, desired_speed)
        };

        //println!("Speed: {:?}", speed_instructions);
        

        //Move to starting position
         let start_pos = [
            traj[0].x,
            traj[0].y,
            traj[0].z,
         ];
        println!("START height: {}", traj[0].z);
        self.write_marker(&test_data.data_filename, "TEST STARTED");
        println!("Moving to startpos : {:?}", start_pos);
        self.set_pos(traj[0]);

        //Setup and connect EGM
        let egm_client = self.connect_egm_pose().expect("Failed to connect to EGM");

        if self.start_egm_stream_speed().is_err() {
            println!("Failed to start the egm stream")
        } else {
            println!("EGM stream started");
        };
        egm_client
            .recv_and_connect()
            .expect("Failed to return connection");

        let mut seqno = 0;
        let mut cnt = 0;
        let mut desired_speed: [f64; 3];

        //Run the trajectory 
        for instruction in speed_instructions.iter() {
            //Get the time limit
            let time_lim = instruction.duration;

            //Start the timer
            let local_time = SystemTime::now();

            //While the timer is running
            while local_time.elapsed().unwrap().as_secs_f64() < time_lim {
                //Get the egm message
                let msg = egm_client.recv_egm().expect("Failed to get egm message");

                let time = msg.get_time().expect("Failed to get egm time");

                //Log the robot information gathered by the EGM using
                let _ = self.egm_update_state(msg, false);
                self.store_state(&test_data.data_filename, cnt);

                if self.limit_check() {
                    println!("Out of bounds");
                    egm_client.egm_end();
                    self.go_home_pos();
                    self.write_marker(&test_data.data_filename, "TEST OUT OF  SAFETY BOUNDS");
                    return;
                }

                //Send the desired linear speeds
                let sensor: EgmSensor = EgmSensor::set_speed(
                    seqno,
                    time,
                    instruction.lin_speeds,
                    instruction.rot_speeds
                );

                egm_client
                    .send_egm(sensor)
                    .expect("Failed to send sensor info");
                seqno += 1;
                cnt += 1;
            }
        }
        self.write_marker(&test_data.data_filename, "TEST ENDED");

        //End the EGM client
        egm_client.egm_end();

        //Go to the home position
        self.go_home_pos();
        println!("Trajectory complete");

    }

    ///A geo test that consists of three phases and aims to impart a desired force in the sand
    fn geo_test_regime(&mut self) {
        //Get the user to input a force function
        let ffunc = ForceFunctionGenerator::user_interface().unwrap();

        //Max speed clamp for the force controller
        const MAX_SPEED: f64 = 10.0;


        if !self.force_mode_flag {
            println!("Force mode not set! Returning!");
            return;
        }

        let mut phase_1: bool = false;

        let mut phase_2: bool = true;        
        
        if self.force_axis == 2 {
            phase_1 = true;
            phase_2 = true;
        }

        //Create the test data and the filepaths
        let mut test_data = TestData::create_test_data(self.config.test_fp(), self.force_mode_flag);

        //Create copys of the config for the threads
        let fp_copy = test_data.filepath.clone();
        let test_name_copy = test_data.test_name.clone();

        //Store the desired trajectory
        test_data.store_desired_trajectory();

        //Store the desired force profile
        let ffunc_fp = format!("{}/forcefunc_{}.txt", fp_copy, test_name_copy);
        let _ = ffunc.save_to_file(&ffunc_fp);

        //Calcualte the speed intructions
        let desired_speed = 0.1;
        let desired_rot_speed = 10.0;
        let (traj, rots) = test_data.traj;
        
        let speed_instructions = if let Some(rots) = rots{
            units::calc_pose_timing(&traj, &rots, desired_speed, desired_rot_speed)

        }else{  
            units::calc_xyz_timing(&traj, desired_speed)
        };
        let mut total_time = 0.0;

        for instruction in speed_instructions.iter() {
            total_time += instruction.duration;
        }

        //Calculate the associated force instructions
        let force_vals = ffunc.sig_vals();
        self.force_target = force_vals[0];

        let force_times = ffunc.as_time_f64(total_time);

        //Setup the force controller
        let mut force_controller = PIDController::create_PID(0.001, 0.0005, 0.001);    
        

        

        //Original

        //NOTE: These values are good for unfiltered
        let unfilt_phase3_gains = [0.02, 0.003, 0.001];



        //Softer gains for lower force threshold   
        let mut max_targ = 0.0;
        let softer_gains = [0.01, 0.003, 0.0001];
        

        //Setup the config information
        self.config.set_phase2_cntrl(force_controller.to_string());
        self.config.set_phase3_cntrl(format!("PID - P:{},I:{},D:{}",unfilt_phase3_gains[0], unfilt_phase3_gains[1], unfilt_phase3_gains[2]));


        //Setup the force filter
        //Noramlised from 0-1 (1 is the nyqusit frequency roughly 250Hz)
        const FILTER_CUTOFF : f64 = 5.0/250.0;
        let (b, a) = butter(2, FILTER_CUTOFF, "lowpass").expect("Failed to create filter");
        let (b, a) : ([f64;3], [f64;3]) = (b.try_into().expect("Failed to convert b to array"), a.try_into().expect("Failed to convert a to array"));
        let biquad = BiquadCoeffs::from_ba(b, a).expect("Failed to create biquad coeffs");
        let mut filt = StreamingIIR::new(vec![biquad]).expect("Failed to create IIR");

        //D = 0.001 too low - integral increased for steady state err reduction
        let filt_phase3_gains = [0.001, 0.001, 0.0001]; 

        //Log the config
        self.log_config(&test_data.config_filename);

        
        self.go_home_pos();

        let start_pos = [
            traj[0].x,
            traj[0].y,
            traj[0].z,
        ];

        println!("START height: {}", traj[0].z);

        self.write_marker(&test_data.data_filename, "TEST STARTED");

        //Move to the starting point
        self.set_pos(traj[0]);

        //Embed self if doing horizontal loading - simplistic  approach
        if self.force_axis != 2 {
            self.set_pos(Point::from([start_pos[0], start_pos[1], start_pos[2] - 25.0]))
        }

        //Read the values once
        self.update_rob_info();

         //Spin up the depth cam subsystem thread
        let rust_filepath = test_data.filepath;

        //Create the thread piping system
        let(pos_tx, pos_rx)  = watch::channel([self.pos[0] as f32, self.pos[1] as f32, self.pos[2] as f32, self.ori[0] as f32, self.ori[1] as f32, self.ori[2] as f32, self.ori[3] as f32]);

        let (hmap_tx, hmap_rx) = mpsc::channel();

        let (cntrl_tx, cntrl_rx) = watch::channel(0);

        //Spawn the cam system thread
        println!("Spinning up camera control thread....");
        let cam_sys_thread = thread::spawn(|| {
            if let Ok(mut cam_sys) = CamSysCntrl::default_connect(pos_rx, hmap_tx, cntrl_rx, rust_filepath){

                cam_sys.start_system().unwrap();

                println!("Thread closed...");

        }else{
            println!("failed to connect to cams...");
        }});


        let mut cnt = 0;

        //Setup and connect EGM
        let egm_client = self.connect_egm_pose().expect("Failed to connect to EGM");

        if self.start_egm_stream_speed().is_err() {
            println!("Failed to start the egm stream")
        } else {
            println!("EGM stream started");
        };
        egm_client
            .recv_and_connect()
            .expect("Failed to return connection");

        let mut seqno = 0;

        let mut desired_speed: [f64; 3];

        //SETUP COMPLETE-----------------------

        //Phase 1 - position control until target force reached

        if phase_1 {
            println!("PHASE 1: FINDING TARGET FORCE");

            self.write_marker(&test_data.data_filename, "PHASE 1 STARTED");

            //Find the vert force------------------------------

            //Set z-speed to move down into material
            desired_speed = [0.0, 0.0, -1.0];

            //Move down until target z-force reached
            while (self.force[self.force_axis]).abs() < self.force_target.abs() {
                let recv_msg = egm_client.recv_egm().unwrap();
                let time = recv_msg.get_time().unwrap();

                //Log the robot information gathered by the EGM using
                let _ = self.egm_update_state(recv_msg, false);

                self.filt_force = filt.process_sample(self.force[self.force_axis]);

                self.store_state(&test_data.data_filename, cnt);

                // println!("Z force diff:{}", self.force_target - self.force.2);

                 //Update the mapping tool
                pos_tx.send_replace([self.pos[0] as f32, self.pos[1] as f32, self.pos[2] as f32, self.ori[0] as f32, self.ori[1] as f32, self.ori[2] as f32, self.ori[3] as f32]);


                if self.limit_check() {
                    println!("Out of bounds");
                    egm_client.egm_end();
                    self.go_home_pos();
                    self.write_marker(&test_data.data_filename, "TEST OUT OF  SAFETY BOUNDS");
                    return;
                }

                //Update the robot EGM requirements
                egm_client
                    .send_egm(EgmSensor::set_pose_set_speed(
                        seqno,
                        time,
                        [0.0, 0.0, 0.0],
                        self.ori.into(),
                        desired_speed,
                    ))
                    .unwrap();

                seqno += 1;
                cnt += 1;
            }

            println!("GEOTECH- Phase 1 Complete!");
            self.write_marker(&test_data.data_filename, "PHASE 1 END");
        }

        let mut desired_speed : [f64; 3] = [0.0, 0.0, 0.0];

        //Phase 2 - force control until target force is stabilised (PID 1)
        if phase_2 {
            println!("PHASE 2: Stabilising load");

            
        if self.force_axis != 2{
            println!("Horizontal gain set!");
            force_controller.update_gains(unfilt_phase3_gains[0], unfilt_phase3_gains[1], unfilt_phase3_gains[2]);
        }


            let mut force_stable = false;
            let mut force_errs: Vec<f64> = vec![];
            //Minimum of 500 measurements taken - just to prove its stable
            const FORCE_ERR_ROLL_AVG: usize = 2500;
            let force_avg_threshold: f64 = match self.force_target {
                10.0 => 0.2,
                25.0 => 0.2,
                _ => 0.05,
            };

            //Actual values have to be within 30% of the desired force
            const FORCE_THRESH_CNT: usize = 500;
            //The force threshold is based on the inverse of the magnitude
            let force_threshold: f64 = match self.force_target {
                10.0 => 0.2,
                25.0 => 0.2,
                _ => 0.05,
            };

            self.write_marker(&test_data.data_filename, "PHASE 2 STARTED");
            while !force_stable {
                let recv_msg = egm_client.recv_egm().unwrap();
                let time = recv_msg.get_time().unwrap();

                //Log the robot information gathered by the EGM using
                let _ = self.egm_update_state(recv_msg, false);
                self.filt_force = filt.process_sample(self.force[self.force_axis]);
                self.store_state(&test_data.data_filename, cnt);

                 //Update the mapping tool
                pos_tx.send_replace([self.pos[0] as f32, self.pos[1] as f32, self.pos[2] as f32, self.ori[0] as f32, self.ori[1] as f32, self.ori[2] as f32, self.ori[3] as f32]);


                if self.limit_check() {
                    println!("Out of bounds");
                    egm_client.egm_end();
                    self.go_home_pos();
                    self.write_marker(&test_data.data_filename, "TEST OUT OF  SAFETY BOUNDS");
                    return;
                }

                //Apply the controller
                let force_speed = force_controller
                    .calc_op(self.force_err)
                    .expect("Failed to calculate desired z speed")
                    .clamp(-MAX_SPEED, MAX_SPEED);                

                if self.force_axis == 1{
                    desired_speed[self.force_axis] = -force_speed;
                }else{
                    desired_speed[self.force_axis] = force_speed;
                }

                //Update the robot EGM requirements
                egm_client
                    .send_egm(EgmSensor::set_pose_set_speed(
                        seqno,
                        time,
                        [0.0, 0.0, 0.0],
                        self.ori.into(),
                        desired_speed,
                    ))
                    .unwrap();

                seqno += 1;
                cnt += 1;

                //Calc the force error and add to rolling average list
                if force_errs.len() < FORCE_ERR_ROLL_AVG {
                    force_errs.push(self.force_err);
                } else {
                    force_errs.remove(0);
                    force_errs.push(self.force_err);
                }

                //Check if the rolling average is within an acceptable range
                //Check if every value in the rolling queue is within the required threshold
                if force_errs.len() == FORCE_ERR_ROLL_AVG {
                    let mut force_sum = 0.0;
                    let force_avg: f64;

                    let mut all_within = true;
                    //Check that the rolling average is within 10% (globally correct)
                    for (i, force) in force_errs.iter().enumerate() {
                        force_sum += force;

                        //Check that the actual previous values are within 30% (locally correct)
                        //Higher threshold to account for noise
                        if i >= FORCE_THRESH_CNT {
                            let curr_val = force / self.force_target;
                            if curr_val.abs() > force_threshold {
                                //println!("Failed at: {curr_val}");
                                all_within = false;
                                break;
                            }
                        }
                    }

                    if all_within {
                        //Check that the global average is okay
                        force_avg = force_sum / FORCE_ERR_ROLL_AVG as f64;
                        if (force_avg / self.force_target).abs() < force_avg_threshold {
                            //Count the force as stable
                            force_stable = true;
                        } else {
                            println!("GLOBAL AVG INCORRECT: {force_avg}")
                        }
                    }
                }
            }

            println!("GEOTECH - PHASE 2 COMPLETE!");
            self.write_marker(&test_data.data_filename, "PHASE 2 ENDED");
        }

        //Phase 3 - Complete trajectory whilst (PID)

        //Update controller gains
        force_controller.update_gains(unfilt_phase3_gains[0], unfilt_phase3_gains[1], unfilt_phase3_gains[2]);
        //force_controller.update_gains(filt_phase3_gains[0], filt_phase3_gains[1], filt_phase3_gains[2]);

        //Start the trajectory

        println!("GEOTECH - PHASE 3");
        println!("Running time: {}", total_time);
        //println!("PID Settings: {}", force_controller.controller());

        self.write_marker(&test_data.data_filename, "PHASE 3 STARTED");


        let mut curr_force_val: usize = 0;

        let global_start = SystemTime::now();

        //const OPT_STEP_CNT : usize = 250;
        //let mut optim_tick = 0;
        //let mut err_hist : [f64; OPT_STEP_CNT] = [0.0;OPT_STEP_CNT];


       

        for instruction in speed_instructions.iter() {
            //Get the time limit
            let time_lim = instruction.duration;

            //Start the timer
            let local_time = SystemTime::now();

            //While the timer is running

            while local_time.elapsed().unwrap().as_secs_f64() < time_lim {
                //Check if the desired force value needs to be updated
                if global_start.elapsed().unwrap().as_secs_f64() >= force_times[curr_force_val]
                    && curr_force_val <= ffunc.force_changes()
                {
                    curr_force_val += 1;
                    self.force_target = force_vals[curr_force_val];

                    //Stiffness aware force control 
                    if self.force_axis == 2{
                        if self.force_target > max_targ{
                            max_targ = self.force_target;   
                            force_controller.update_gains(unfilt_phase3_gains[0], unfilt_phase3_gains[1], unfilt_phase3_gains[2]);                     
                        }else if self.force_target < max_targ{ //If the target is lower than the maximum seen target
                            force_controller.update_gains(softer_gains[0], softer_gains[1], softer_gains[2]);
                        }
                     }
                    //println!("New force target: {}", self.force_target);
                }

           

                //Get the egm message
                let msg = egm_client.recv_egm().expect("Failed to get egm message");

                let time = msg.get_time().expect("Failed to get egm time");

                //Log the robot information gathered by the EGM using
                //let _ = self.egm_update_state(msg, true); FILTERED FORCE ERR
                let _ = self.egm_update_state(msg, false); 
                self.filt_force = filt.process_sample(self.force[self.force_axis]);
                self.store_state(&test_data.data_filename, cnt);


                 //Update the mapping tool
                pos_tx.send_replace([self.pos[0] as f32, self.pos[1] as f32, self.pos[2] as f32, self.ori[0] as f32, self.ori[1] as f32, self.ori[2] as f32, self.ori[3] as f32]);


                if self.limit_check() {
                    println!("Out of bounds");
                    egm_client.egm_end();
                    self.go_home_pos();
                    self.write_marker(&test_data.data_filename, "TEST OUT OF  SAFETY BOUNDS");
                    return;
                }
             

                //Apply the controller
                let force_speed : f64 = /*if (!stable  || optim_tick != OPT_STEP_CNT || true)*/{
                    //Save the error history
                    //err_hist[optim_tick] = self.force_err;
                    //optim_tick += 1;

                    force_controller
                    .calc_op(self.force_err)
                    .expect("Failed to calculate desired axis speed")
                    .clamp(-MAX_SPEED, MAX_SPEED)                    
                };/*else{ //If the robot is in a stable position tune it also
                    optim_tick = 0;

                    force_controller.calc_op_and_tune(self.force_err, &err_hist)
                    .expect("Failed to calculate desired axis speed")
                    .clamp(-MAX_SPEED, MAX_SPEED) 
                }*/

                if force_speed.is_nan(){
                    panic!("Invalid speed!")
                }


                //Load the lateral instructions - then set the force_controlled axis to the desired speed
                desired_speed = instruction.lin_speeds;

                //UNKNOWN BUG IN Y FORCE CONTROL ----- NEEDS INVERTING?
                if self.force_axis == 1{
                    desired_speed[self.force_axis] = -force_speed;
                }else{
                    desired_speed[self.force_axis] = force_speed;
                }

            

                let sensor: EgmSensor = EgmSensor::set_speed(
                    seqno,
                    time,
                    desired_speed,
                    instruction.rot_speeds
                );
                egm_client
                    .send_egm(sensor)
                    .expect("Failed to send sensor info");
                seqno += 1;
                cnt += 1;
            }
        }
        self.write_marker(&test_data.data_filename, "PHASE 3 ENDED");

        //Send the off signal to the mapping thread
        cntrl_tx.send_replace(1);

        //End the EGM client
        egm_client.egm_end();

        //Go back to home pos
        self.go_home_pos();

        println!("Trajectory done!");

        self.write_marker(&test_data.data_filename, "TEST END");
    }



      ///A geo test that consists of three phases and aims to impart a desired force in the sand
    fn force_cntrl_no_phase(&mut self) {
        //Get the user to input a force function
        let ffunc = ForceFunctionGenerator::user_interface().unwrap();

        const MAX_SPEED: f64 = 10.0;

        if !self.force_mode_flag {
            println!("Force mode not set! Returning!");
            return;
        }

        //Create the test data and the filepaths
        let mut test_data = TestData::create_test_data(self.config.test_fp(), self.force_mode_flag);

        //Create copys of the config for the threads
        let fp_copy = test_data.filepath.clone();
        let test_name_copy = test_data.test_name.clone();

        //Store the desired trajectory
        test_data.store_desired_trajectory();

        //Store the desired force profile
        let ffunc_fp = format!("{}/forcefunc_{}.txt", fp_copy, test_name_copy);
        let _ = ffunc.save_to_file(&ffunc_fp);

        //Calcualte the speed intructions
        let desired_speed = 0.1;
        let desired_rot_speed = 10.0;
        let (traj, rots) = test_data.traj;
        
        let speed_instructions = if let Some(rots) = rots{
            units::calc_pose_timing(&traj, &rots, desired_speed, desired_rot_speed)

        }else{  
            units::calc_xyz_timing(&traj, desired_speed)
        };
        let mut total_time = 0.0;
        for instruction in speed_instructions.iter() {
            total_time += instruction.duration;
        }

        //Calculate the associated force instructions
        let force_vals = ffunc.sig_vals();
        self.force_target = force_vals[0];

        let force_times = ffunc.as_time_f64(total_time);

        //Setup the force controller
        let mut force_controller = AdmittanceAndIntegralController::create(5.0, 75.0, 0.0, 0.0005, traj[0].z);


        //Setup the force filter
        //Noramlised from 0-1 (1 is the nyqusit frequency roughly 250Hz)        
        const FILTER_CUTOFF : f64 = 1.0/250.0;
        let (b, a) = butter(2, FILTER_CUTOFF, "lowpass").expect("Failed to create filter");
        let (b, a) : ([f64;3], [f64;3]) = (b.try_into().expect("Failed to convert b to array"), a.try_into().expect("Failed to convert a to array"));
        let biquad = BiquadCoeffs::from_ba(b, a).expect("Failed to create biquad coeffs");
        let mut filt = StreamingIIR::new(vec![biquad]).expect("Failed to create IIR");

        

        //Log the config
        self.log_config(&test_data.config_filename);

        
        self.go_home_pos();

        let start_pos = [
            traj[0].x,
            traj[0].y,
            traj[0].z,
        ];

        println!("START height: {}", traj[0].z);

        self.write_marker(&test_data.data_filename, "TEST STARTED");

        //Move to the starting point
        self.set_pos(traj[0]);

        //Embed self if doing horizontal loading - simplistic  approach
        if self.force_axis != 2 {
            self.set_pos(Point::from([start_pos[0], start_pos[1], start_pos[2] - 25.0]))
        }

        //Read the values once
        self.update_rob_info();

         //Spin up the depth cam subsystem thread
        let rust_filepath = test_data.filepath;

        //Create the thread piping system
        let(pos_tx, pos_rx)  = watch::channel([self.pos[0] as f32, self.pos[1] as f32, self.pos[2] as f32, self.ori[0] as f32, self.ori[1] as f32, self.ori[2] as f32, self.ori[3] as f32]);

        let (hmap_tx, hmap_rx) = mpsc::channel();

        let (cntrl_tx, cntrl_rx) = watch::channel(0);

        //Spawn the cam system thread
        println!("Spinning up camera control thread....");
        let cam_sys_thread = thread::spawn(|| {
            if let Ok(mut cam_sys) = CamSysCntrl::default_connect(pos_rx, hmap_tx, cntrl_rx, rust_filepath){

                cam_sys.start_system().unwrap();

                println!("Thread closed...");

        }else{
            println!("failed to connect to cams...");
        }});


        let mut cnt = 0;

        //Setup and connect EGM
        let egm_client = self.connect_egm_pose().expect("Failed to connect to EGM");

        if self.start_egm_stream_speed().is_err() {
            println!("Failed to start the egm stream")
        } else {
            println!("EGM stream started");
        };
        egm_client
            .recv_and_connect()
            .expect("Failed to return connection");

        let mut seqno = 0;

        let mut desired_speed: [f64; 3] = [0.0, 0.0, 0.0];

        //SETUP COMPLETE-----------------------

        //Phase 3 - Complete trajectory whilst moving
        //Start the trajectory

        println!("GEOTECH - PHASE 3");
        println!("Running time: {}", total_time);

        self.write_marker(&test_data.data_filename, "PHASE 3 STARTED");


        let mut curr_force_val: usize = 0;

        let global_start = SystemTime::now();

        let mut filter_on = false;

       

        for (i, instruction) in speed_instructions.iter().enumerate() {
            //Get the time limit
            let time_lim = instruction.duration;

            //Start the timer
            let local_time = SystemTime::now();

            force_controller.set_target_pos(traj[i].z);

            //While the timer is running

            while local_time.elapsed().unwrap().as_secs_f64() < time_lim {
                //Check if the desired force value needs to be updated
                if global_start.elapsed().unwrap().as_secs_f64() >= force_times[curr_force_val]
                    && curr_force_val <= ffunc.force_changes()
                {
                    curr_force_val += 1;
                    self.force_target = force_vals[curr_force_val];
                }
           

                //Get the egm message
                let msg = egm_client.recv_egm().expect("Failed to get egm message");

                let time = msg.get_time().expect("Failed to get egm time");

                //Log the robot information gathered by the EGM using
                let _ = self.egm_update_state(msg, filter_on);
                self.filt_force = filt.process_sample(self.force[self.force_axis]);
                self.store_state(&test_data.data_filename, cnt);


                 //Update the mapping tool
                pos_tx.send_replace([self.pos[0] as f32, self.pos[1] as f32, self.pos[2] as f32, self.ori[0] as f32, self.ori[1] as f32, self.ori[2] as f32, self.ori[3] as f32]);


                if self.limit_check() {
                    println!("Out of bounds");
                    egm_client.egm_end();
                    self.go_home_pos();
                    self.write_marker(&test_data.data_filename, "TEST OUT OF  SAFETY BOUNDS");
                    return;
                }             

                //Apply the controller
                let force_speed : f64 ={                  
                    //Set to 2 which is vertical -- the current desired speed is assumed to be the robot velocity
                    force_controller
                    .calc_op( self.force_err, self.pos[self.force_axis])
                    .clamp(-MAX_SPEED, MAX_SPEED)                    
                };

                if force_speed.is_nan(){
                    panic!("Invalid speed!")
                }

                //Load the lateral instructions - then set the force_controlled axis to the desired speed
                desired_speed = instruction.lin_speeds;

                //Invert direction for compenstation with force acis
                if self.force_axis == 1{
                    desired_speed[self.force_axis] = -force_speed;
                }else{
                    desired_speed[self.force_axis] = force_speed;
                }            

                let sensor: EgmSensor = EgmSensor::set_speed(
                    seqno,
                    time,
                    desired_speed,
                    instruction.rot_speeds
                );
                egm_client
                    .send_egm(sensor)
                    .expect("Failed to send sensor info");
                seqno += 1;
                cnt += 1;

                //Turn on the filter after a few measurements have been taken
                if !filter_on && cnt > 10{
                    filter_on = true;
                }


            }
        }
        self.write_marker(&test_data.data_filename, "PHASE 3 ENDED");

        //Send the off signal to the mapping thread
        cntrl_tx.send_replace(1);

        //End the EGM client
        egm_client.egm_end();

        //Go back to home pos
        self.go_home_pos();

        println!("Trajectory done!");

        self.write_marker(&test_data.data_filename, "TEST END");
    }






    ///Requests the xyz position of the TCP from the robot and stores it in the robot info
    fn req_xyz(&mut self) {
        //Request the info
        if let Ok(recv) = self.socket.req("GTPS:0") {
            //Format the string
            let recv = string_tools::rem_first_and_last(&recv);
            let xyz_vec = string_tools::str_to_vector(recv);

            //Check that the vector is the right length
            if xyz_vec.len() != 3 {
                println!("XYZ pos read error!");
                self.pos = [f64::NAN; 3];
            } else {
                //Store the pos in the robot info
                self.pos = [xyz_vec[0], xyz_vec[1], xyz_vec[2]];

                //println!("CURR POS: {:?}", self.pos);
            }
        } else {
            //If the socket request returns nothing
            println!("WARNING ROBOT DISCONNECTED");
            self.disconnected = true;
        }
    }

    ///Requests the orientation information
    fn req_ori(&mut self) {
        //Request the info
        if let Ok(recv) = self.socket.req("GTOR:0") {
            //Format the string
            let recv = string_tools::rem_first_and_last(&recv);

            let ori_vec = string_tools::str_to_vector(recv);

            //Check that the vector is the right length
            if ori_vec.len() != 4 {
                println!("ORI pos read error!");
                self.ori = [f64::NAN;4];
            } else {
                //Store the pos in the robot info
                self.ori = [ori_vec[0], ori_vec[1], ori_vec[2], ori_vec[3]];
            }
        } else {
            //If the socket request returns nothing
            println!("WARNING ROBOT DISCONNECTED");
            self.disconnected = true;
        }
    }

    ///Requests joint angle information
    fn req_jnt_angs(&mut self) {
        //Request the info
        if let Ok(recv) = self.socket.req("GTJA:0") {
            //Format the string
            let recv = string_tools::rem_first_and_last(&recv);
            let jtang_vec = string_tools::str_to_vector(recv);

            //Check that the vector is the right length
            if jtang_vec.len() != 6 {
                println!("joint angle read error!");
                println!("Expected: 6. Actual: {}", jtang_vec.len());
                self.jnt_angles = [f64::NAN;6];
            } else {
                //Store the pos in the robot info
                self.jnt_angles = [
                    jtang_vec[0],
                    jtang_vec[1],
                    jtang_vec[2],
                    jtang_vec[3],
                    jtang_vec[4],
                    jtang_vec[5],
                ];
            }
        } else {
            //If the socket request returns nothing
            println!("WARNING ROBOT DISCONNECTED");
            self.disconnected = true;
        }
    }

    ///Requests 6-axis force information
    fn req_force(&mut self) {
        //Request the info
        if let Ok(recv) = self.socket.req("GTFC:0") {
            //Format the string
            let recv = string_tools::rem_first_and_last(&recv);
            let fc_vec = string_tools::str_to_vector(recv);

            //Check that the vector is the right length
            if fc_vec.len() != 6 {
                println!("joint angle read error!");
                println!("Expected: 6. Actual: {}", fc_vec.len());
                self.force = [f64::NAN, f64::NAN, f64::NAN, f64::NAN, f64::NAN, f64::NAN];
            } else {
                //Store the pos in the robot info
                self.force = [
                    fc_vec[0], fc_vec[1], fc_vec[2], fc_vec[3], fc_vec[4], fc_vec[5],
                ];
            }
        } else {
            //If the socket request returns nothing
            println!("WARNING ROBOT DISCONNECTED");
            self.disconnected = true;
        }
    }

    ///Requests the model name of the robot
    fn req_model(&mut self) -> Result<String, anyhow::Error> {
        //Request the model name
        if let Ok(model) = self.socket.req("RMDL:0") {
            Ok(model)
        } else {
            bail!("Unable to identify model]")
        }
    }

    ///Helper function that requests all the relevant information from the robot
    fn update_rob_info(&mut self) {
        self.req_xyz();
        if self.disconnected {
            return;
        }
        self.req_ori();

        if self.disconnected {
            return;
        }
        self.req_force();

        if self.disconnected {
            return;
        }

        if self.disconnected {}
    }

    ///Saves the robot state (i.e. the test data) in a given file
    fn store_state(&mut self, filename: &str, i: i32) {
        //Open the file (or create if it doesn't exist)
        let mut file = OpenOptions::new()
            .append(true)
            .open(filename.trim())
            .unwrap();

        //See whether to transofmr the data by the
        let line: String =
            //Format the line to write
            format!(
                "{},{:?},{},{},{},{},{},{},{},{},{},{},{},{},{},{},{}",
                i,
                SystemTime::now()
                    .duration_since(SystemTime::UNIX_EPOCH)
                    .unwrap()
                    .as_secs_f64(),
                //Make sure that you don't print a lack of information in the data
                self.pos[0],
                self.pos[1],
                self.pos[2],
                self.ori[0],
                self.ori[1],
                self.ori[2],
                self.ori[3],
                self.force[0],
                self.force[1],
                self.force[2],
                self.force[3],
                self.force[4],
                self.force[5],
                self.force_err,
                self.filt_force
            );

        //Write to the file - indicating if writing failed (but don't worry about it!)
        if let Err(e) = writeln!(file, "{}", line) {
            eprint!("Couldn't write to file: {}", e);
        }
    }

    ///Write a marker to the given file with a timestamp (used for marking certain milestones in tests)
    fn write_marker(&mut self, filename: &str, comment: &str) {
        //Open the file (or create if it doesn't exist)
        let mut file = OpenOptions::new()
            .append(true)
            .create(true)
            .open(filename.trim())
            .unwrap();

        let line = format!(
            "!{:?}: {}",
            SystemTime::now()
                .duration_since(SystemTime::UNIX_EPOCH)
                .unwrap()
                .as_secs_f64(),
            comment
        );

        //Write to the file - indicating if writing failed (but don't worry about it!)
        if let Err(e) = writeln!(file, "{}", line) {
            eprint!("Couldn't write to file: {}", e);
        }
    }

    ///Save the test configuration information
    fn log_config(&mut self, filepath: &str) {
        //println!("{filepath}");

        //Create the config file and save the config info
        let mut file = OpenOptions::new()
            .append(true)
            .create(true)
            .open(filepath.trim())
            .unwrap();

        //Save another line with the robot pos/ori config data
        let line = format!(
            "ROB: NAME: \"{}\" POS:[{},{},{}] ORI:[{},{},{}] EMB:[{}]",
            self.config.rob_info.rob_name(),
            self.config.rob_info.pos_to_zero()[0],
            self.config.rob_info.pos_to_zero()[1],
            self.config.rob_info.pos_to_zero()[2],
            self.config.rob_info.ori_to_zero()[0],
            self.config.rob_info.ori_to_zero()[1],
            self.config.rob_info.ori_to_zero()[2],
            self.config.rob_info.min_embed_height()
        );

        writeln!(file, "{}", line).expect("FAILED TO WRITE ROB TO CONFIG - CLOSING");

        //Save a line indicating if the data is pre-transformed
        let line = format!("COORDS PRE-TRANSFORMED?:{}", TRANSFORM_TO_WORK_SPACE);

        writeln!(file, "{}", line).expect("FAILED TO WRITE TRANSFORM FLAG TO CONFIG - CLOSING");

        let line = format!(
            "FC_MODE:{} FC_AXIS:{}, FC_TARGET:{}",
            self.force_mode_flag, self.force_axis, self.force_target
        );
        writeln!(file, "{}", line).expect("FAILED TO WRITE FORCE CONTROL CONFIG - CLOSING");

        //If the force mode is high - store the controller configs
        if self.force_mode_flag {
            let line = format!("PHASE2 CONTROLLER: {}", self.config.phase2_cntrl_settings);
            writeln!(file, "{}", line)
                .expect("FAILED TO WRITE PHASE 2 CONTROLLER CONFIG - CLOSING");

            let line = format!("PHASE3 CONTROLLER: {}", self.config.phase3_cntrl_settings);
            writeln!(file, "{}", line)
                .expect("FAILED TO WRITE PHASE 3 CONTROLLER CONFIG - CLOSING");
        }
    }

    ///Calculate the error between the measured force and the target force
    fn calc_force_err(&mut self, filt : bool) -> Result<f64, anyhow::Error> {
        //Check that force mode is enabled (otherwise there's no point in calcing the error
        if self.force_mode_flag {
            //Extract the correct axis information
            //Return the error (not absed because we want to know if we are over or under)


            if filt{
                self.force_err = self.filt_force  -self.force_target;

            }else{
                self.force_err = self.force[self.force_axis] - self.force_target;
            }


            Ok(self.force_err)
        } else {
            bail!("Not in force mode! Force error meaningless");
        }
    }

    //EGM commands---------------------------------------------------------------------------------
    ///Create a UDP EGM socket and ask the robot to connect
    fn connect_egm_pose(&mut self) -> Result<EgmServer, anyhow::Error> {
        let serv = if self.local {
            EgmServer::local()
        } else {
            EgmServer::remote()
        };

        //Request the robot connect to the UDP socket
        self.socket.req("EGPS:0")?;

        Ok(serv)
    }

    ///Start the EGM stream in speed mode
    fn start_egm_stream_speed(&mut self) -> Result<(), anyhow::Error> {
        println!("Requesting starting EGM");

        self.socket.req("EGSS:0")?;

        //println!("EGM speed stream started");

        Ok(())
    }

    ///Start the EGM in pose mode
    fn start_egm_stream_pose(&mut self) -> Result<(), anyhow::Error> {
        self.socket.req("EGST:0")?;

        Ok(())
    }

    ///Stop the EGM stream
    fn stop_egm_stream(&mut self) -> Result<(), anyhow::Error> {
        self.socket.req("EGSP:0")?;

        Ok(())
    }

    ///Update the state of the robot using the EGM response from the robot
    fn egm_update_state(&mut self, msg: EgmRobot, filt_ferr : bool) -> Result<(), anyhow::Error> {
        //Update position
        if let Some(pos) = msg.get_pos_xyz() {
            self.pos = pos.into();
        } else {
            bail!("Failed to update state - pos");
        };

        //Update orientation
        if let Some(ori) = msg.get_quart_ori() {
            self.ori = ori.into();
        } else {
            bail!("Failed to update state - ori");
        };

        //Update current measured force
        if let Some(force) = msg.get_measured_force() {
            self.force = force;
        } else {
            bail!("Failed to update state - force");
        };

        //if force mode update force error
        if self.force_mode_flag {
            self.calc_force_err(filt_ferr)?;
        }

        Ok(())
    }

    ///Checks whether the robot is within the specified allowed cartesian limits
    fn limit_check(&mut self) -> bool {
        let min_x = 22.0;
        let min_y = 1350.0;
        let min_z = -50.0;
        let max_x = 790.0;
        let max_y = 2650.0;
        let max_z = 2000.0;

        if self.pos[0] > max_x || self.pos[0] < min_x {
            return true;
        }
        if self.pos[1] > max_y || self.pos[1] < min_y {
            return true;
        }
        if self.pos[2] > max_z || self.pos[2] < min_z {
            return true;
        }

        false
    }

    ///The load cell verification script
    /// Robot moves to three seperate poses and the force is measured for 1000 ticks and stored
    fn verify_load_cell(&mut self) {
        //The two positions
        let rotate_joints = (81.0, 12.2, 34.0, 0.0, 54.80, -118.38);
        let tool_change_joints = (21.15, 42.0, 59.0, 0.0, -57.07, -114.51);

        //The four orientations
        let ori_zero = Quaternion::from([0.0, 1.0, 0.0, 0.0]);
        let ori_one = Quaternion::from([0.35218, -0.39616, -0.59986, -0.59933]);
        let ori_two = Quaternion::from([0.187, -0.15665, 0.69299, 0.67843]);
        let ori_three = Quaternion::from([0.16195, 0.43884, 0.83970, 0.27583]);

        let oris = [ori_zero, ori_one, ori_two, ori_three];

        //Create the test file and the config
        let test_data = TestData::create_test_data(self.config.test_fp(), self.force_mode_flag);
        self.log_config(&test_data.config_filename);

        //Robot move to a position where its easy to attach tools etc
        println!("Moving to attach tool");
        self.set_joints(tool_change_joints);

        //Pause for user input to say tool changed
        wait_for_enter();

        //Go home to ensure clearance for movement to the rotation spot
        self.go_home_pos();

        //Pause for user input to say tool changed
        wait_for_enter();

        //Robot move to a position where it is safe to perform the rotations
        println!("Moving to rotation spot");
        self.set_joints(rotate_joints);

        self.write_marker(&test_data.data_filename, "Test start");
        //For every rotation
        let mut cnt = 0;
        for (i, ori) in oris.iter().enumerate() {
            //Move the robot to the requested orientation
            self.set_ori(*ori);

            //Set the marker in the test file
            self.write_marker(&test_data.data_filename, &format!("ORIENTATION {}", i));

            //Take 1000 force measurements
            for _ in 0..1000 {
                self.update_rob_info();

                //Store the measurement
                self.store_state(&test_data.data_filename, cnt);
                cnt += 1;
            }
        }

        //Go back to the original orientation
        self.set_ori(Quaternion::from([0.0, 1.0, 0.0, 0.0]));

        //Return home
        self.go_home_pos();

        self.write_marker(&test_data.data_filename, "Test end");
    }


    ///Runs a load unload cycle with increasing force targets
    fn stiffness_test(&mut self){

        const MAX_SPEED : f64 = 10.0;

        //Create the test data and the filepaths
        let mut test_data = TestData::create_test_data(self.config.test_fp(), self.force_mode_flag);

        //Determine the target load forces
        let target_forces = [10.0, 25.0, 50.0, 100.0, 200.0, 400.0, 500.0, 1000.0];

        //Determine the controller
        let mut force_controller = PIDController::create_PID(0.02, 0.003, 0.001);

        let (traj, _) = test_data.traj;

        //Move to start position (determined by trajectory choice)
        self.set_pos(traj[0]);

        //Read the values once
        self.update_rob_info();

        //Setup and connect EGM
        let egm_client = self.connect_egm_pose().expect("Failed to connect to EGM");

        if self.start_egm_stream_speed().is_err() {
            println!("Failed to start the egm stream")
        } else {
            println!("EGM stream started");
        };
        egm_client
            .recv_and_connect()
            .expect("Failed to return connection");

        let mut seqno = 0;
        let mut cnt = 0;

        //For each load target
        for target in target_forces{
            //Set the setpoint and load
            self.force_target = target;
            
            println!("LOADING to {}N", self.force_target);
            
            while self.force[2] < self.force_target{


                //Send the speed instruction to the robot via EGM
                let mut desired_speed: [f64; 3];

                //Get the egm message
                let msg = egm_client.recv_egm().expect("Failed to get egm message");

                let time = msg.get_time().expect("Failed to get egm time");

                //Log the robot information gathered by the EGM using
                let _ = self.egm_update_state(msg, false);
                self.store_state(&test_data.data_filename, cnt);

                if self.limit_check() {
                    println!("Out of bounds");
                    egm_client.egm_end();
                    self.go_home_pos();
                    self.write_marker(&test_data.data_filename, "TEST OUT OF SAFETY BOUNDS");
                    return;
                }

                //Apply the controller
                let mut force_speed = force_controller
                    .calc_op(self.force_err)
                    .expect("Failed to calculate desired axis speed")
                    .clamp(-MAX_SPEED, MAX_SPEED);

                //Load the lateral instructions - then set the force_controlled axis to the desired speed
                desired_speed = [0.0, 0.0, force_speed];

                let sensor: EgmSensor = EgmSensor::set_pose_set_speed(
                    seqno,
                    time,
                    [0.0, 0.0, 0.0],
                    self.ori.into(),
                    desired_speed,
                );
                egm_client
                    .send_egm(sensor)
                    .expect("Failed to send sensor info");
                seqno += 1;
                cnt += 1;


                if self.force[2] > self.force_target{
                    println!("REACHED");
                }


            }            

            //Unload to 0 
            self.force_target = 0.0;
            println!("UNLOADING to {}N", self.force_target);
            while self.force[2] > self.force_target{


                    println!("Force: {} - Target: {} - Error: {}", self.force[2], self.force_target, self.force_err);

                    //Send the speed instruction to the robot via EGM
                    let mut desired_speed: [f64; 3];

                    //Get the egm message
                    let msg = egm_client.recv_egm().expect("Failed to get egm message");

                    let time = msg.get_time().expect("Failed to get egm time");

                    //Log the robot information gathered by the EGM using
                    let _ = self.egm_update_state(msg, false);
                    self.store_state(&test_data.data_filename, cnt);

                    if self.limit_check() {
                        println!("Out of bounds");
                        egm_client.egm_end();
                        self.go_home_pos();
                        self.write_marker(&test_data.data_filename, "TEST OUT OF  SAFETY BOUNDS");
                        return;
                    }

                    //Apply the controller
                    let force_speed = force_controller
                        .calc_op(self.force_err)
                        .expect("Failed to calculate desired axis speed")
                        .clamp(-MAX_SPEED, MAX_SPEED);

                    //Load the lateral instructions - then set the force_controlled axis to the desired speed
                    desired_speed = [0.0, 0.0, force_speed];

                    let sensor: EgmSensor = EgmSensor::set_pose_set_speed(
                        seqno,
                        time,
                        [0.0, 0.0, 0.0],
                        self.ori.into(),
                        desired_speed,
                    );
                    egm_client
                        .send_egm(sensor)
                        .expect("Failed to send sensor info");
                    seqno += 1;
                    cnt += 1;
                }
            
            }

            //Load back to final
            self.force_target = *target_forces.last().unwrap();
            while self.force[2] < self.force_target{
                //Send the speed instruction to the robot via EGM
                let desired_speed: [f64; 3];

                //Get the egm message
                let msg = egm_client.recv_egm().expect("Failed to get egm message");

                let time = msg.get_time().expect("Failed to get egm time");

                //Log the robot information gathered by the EGM using
                let _ = self.egm_update_state(msg, false);
                self.store_state(&test_data.data_filename, cnt);

                if self.limit_check() {
                    println!("Out of bounds");
                    egm_client.egm_end();
                    self.go_home_pos();
                    self.write_marker(&test_data.data_filename, "TEST OUT OF  SAFETY BOUNDS");
                    return;
                }

                //Apply the controller
                let force_speed = force_controller
                    .calc_op(self.force_err)
                    .expect("Failed to calculate desired axis speed")
                    .clamp(-MAX_SPEED, MAX_SPEED);

                //Load the lateral instructions - then set the force_controlled axis to the desired speed
                desired_speed = [0.0, 0.0, force_speed];

                let sensor: EgmSensor = EgmSensor::set_pose_set_speed(
                    seqno,
                    time,
                    [0.0, 0.0, 0.0],
                    self.ori.into(),
                    desired_speed,
                );
                egm_client
                    .send_egm(sensor)
                    .expect("Failed to send sensor info");
                seqno += 1;
                cnt += 1;
                }


            self.stop_egm_stream();
            self.go_home_pos();
            println!("Test complete");


        }


        ///Maps the terrain using the trl mapping subsystem 
        fn map_terrain(&mut self){

            //Create the test data
            let mut test_data = TestData::create_test_data(self.config.test_fp(), self.force_mode_flag);
            
            //Create the set of speed instructions
            let desired_speed = 10.0;
            let desired_rot_speed = 10.0;
            let (traj, rots) = test_data.traj;
            
            let speed_instructions = if let Some(rots) = rots{
                units::calc_pose_timing(&traj, &rots, desired_speed, desired_rot_speed)

            }else{  
                units::calc_xyz_timing(&traj, desired_speed)
            };

            //Move to the start position
            self.set_pos(traj[0]);
            self.update_rob_info();


            //Spin up the depth cam subsystem thread
            let rust_filepath = test_data.filepath;

            //Create the thread piping system
            let(pos_tx, pos_rx)  = watch::channel([self.pos[0] as f32, self.pos[1] as f32, self.pos[2] as f32, self.ori[0] as f32, self.ori[1] as f32, self.ori[2] as f32, self.ori[3] as f32]);

            let (hmap_tx, hmap_rx) = mpsc::channel();

            let (cntrl_tx, cntrl_rx) = watch::channel(0);

            //Spawn the cam system thread
            println!("Spinning up camera control thread....");
            let cam_sys_thread = thread::spawn(|| {
                if let Ok(mut cam_sys) = CamSysCntrl::default_connect(pos_rx, hmap_tx, cntrl_rx, rust_filepath){

                    cam_sys.start_system().unwrap();

                    println!("Thread closed...");

            }else{
                println!("failed");
            }});


        //Spin up EGM
        let mut cnt = 0;

        //Setup and connect EGM
        let egm_client = self.connect_egm_pose().expect("Failed to connect to EGM");

        if self.start_egm_stream_speed().is_err() {
            println!("Failed to start the egm stream")
        } else {
            println!("EGM stream started");
        };
        egm_client
            .recv_and_connect()
            .expect("Failed to return connection");

        let mut seqno = 0;

        let mut desired_speed: [f64; 3];

        //Wait for the first heightmap to be recieved before starting the run
        hmap_rx.recv().expect("Failed to get original heightmap");

        for instruction in speed_instructions.iter() {
            //Get the time limit
            let time_lim = instruction.duration;

            //Start the timer
            let local_time = SystemTime::now();

            //While the timer is running

            while local_time.elapsed().unwrap().as_secs_f64() < time_lim {                   

                //Get the egm message
                let msg = egm_client.recv_egm().expect("Failed to get egm message");

                let time = msg.get_time().expect("Failed to get egm time");

                //Log the robot information gathered by the EGM using
                let _ = self.egm_update_state(msg, false);
                self.store_state(&test_data.data_filename, cnt);

                //Update the mapping tool
                pos_tx.send_replace([self.pos[0] as f32, self.pos[1] as f32, self.pos[2] as f32, self.ori[0] as f32, self.ori[1] as f32, self.ori[2] as f32, self.ori[3] as f32]);

                if self.limit_check() {
                    println!("Out of bounds");
                    egm_client.egm_end();
                    self.go_home_pos();
                    self.write_marker(&test_data.data_filename, "TEST OUT OF  SAFETY BOUNDS");
                    return;
                }               

                //Load the lateral instructions 
                desired_speed = instruction.lin_speeds;
                            

                let sensor: EgmSensor = EgmSensor::set_pose_set_speed(
                    seqno,
                    time,
                    [0.0, 0.0, 0.0],
                    self.ori.into(),
                    desired_speed,
                );
                egm_client
                    .send_egm(sensor)
                    .expect("Failed to send sensor info");
                seqno += 1;
                cnt += 1;
            }
        }

        //Send the off signal to the mapping thread
        cntrl_tx.send_replace(1);

        //End the egm running
        egm_client.egm_end();

        println!("Mapping complete");


    }
        
    }


