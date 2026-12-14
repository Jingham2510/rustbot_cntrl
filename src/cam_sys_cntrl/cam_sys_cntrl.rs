//! Used to remotely control the camera subsystem - i.e. extract heightmap information
use std::net::{TcpStream, UdpSocket};
use ssh2::Session;
use ssh2::DisconnectCode;
use anyhow::bail;
use std::io::{Read,Write};
use std::time::Duration;
use std::thread::sleep;
use std::sync::mpsc::Sender;
use rustgeomapping::data_types::heightmap::Heightmap;
use tokio::sync::watch;

///Subsystem control module using ssh and serial
pub struct CamSysCntrl{
    ///Ip of subsystem device
    ip : String,
    ///User name of subsystem device
    user : String,
    ///SSH control session of subsystem
    ssh_sess : Session,
    ///Robot position/orientation reciever
    pos_ori_rx : watch::Receiver<[f32;7]>,
    ///Heightmap transmitter
    heightmap_tx : Sender<Heightmap>,
    ///Control reciever
    cntrl_rx : watch::Receiver<u32>,

    ///Filepath to save the heightmaps
    hmap_fp : String,

    ///Global heightmap
    global_hmap : Heightmap

}


impl CamSysCntrl{

    pub fn default_connect(pos_ori_rx : watch::Receiver<[f32;7]>, heightmap_tx : Sender<Heightmap>, cntrl_rx : watch::Receiver<u32>, hmap_fp :String) -> Result<Self, anyhow::Error>{


        const DEFAULT_IP : &str = "192.168.55.1";
        const DEFAULT_CNTRL_PORT : &str = "22";
        const DEFAULT_USER : &str = "trl";
        const DEFAULT_PASS : &str = "trl";

        println!("Connecting to camera sub-system...");

        //Connect the tcp stream to the device
        if let Ok(tcp) = TcpStream::connect(format!("{}:{}", DEFAULT_IP, DEFAULT_CNTRL_PORT)){

            //Create the ssh session
            if let Ok(mut ssh_sess) = Session::new(){
                //Set the tcp stream
                ssh_sess.set_tcp_stream(tcp);

                //Confirm the ssh connection
                ssh_sess.handshake()?;

                ssh_sess.userauth_password(DEFAULT_USER, DEFAULT_PASS)?;

                if ssh_sess.authenticated(){

                    println!("Authenticated...");

                    Ok(Self{
                        ip : String::from(DEFAULT_IP),
                        user: String::from(DEFAULT_USER),
                        ssh_sess,
                        pos_ori_rx,
                        heightmap_tx,
                        cntrl_rx,
                        hmap_fp,
                        global_hmap : Heightmap::new(1000, 1000)
                    })
                }else{
                    bail!("Failed to authenticate ssh");
                }


            }else{
                bail!("Failed to create ssh session")
            }


        }else{
            bail!("Failed to connect TCP stream to device")
        }
    }


    ///Runs a manual command - mainly for testing
    pub fn cmd_and_resp(&self, cmd : &str) -> String{   
       
        let mut ch_sess = self.ssh_sess.channel_session().unwrap();

        ch_sess.exec(cmd);

        let mut s = String::new();

        ch_sess.read_to_string(&mut s).unwrap();

        ch_sess.wait_close();

        s
    }





    pub fn start_system(&mut self) -> Result<(), anyhow::Error>{

        
        //setup-------------
             
        let mut ch_sess = self.ssh_sess.channel_session().unwrap();
        
        ch_sess.exec(
    "cd Documents/Programming/trl_cam_subsystem/target/release \
            && ./trl_cam_subsystem -auto > subsys.log 2>&1",
        )?;


        //Sleep for 5 seconds to allow subsystem warmup
        sleep(Duration::from_secs(8));
        

        //control loop-----------
        println!("subsytem UDP: {:?}", self.run_system_stream());       



        //Make sure to close the port
        ch_sess.close();

        /*
        
        let mut out : Vec<u8> = vec![];

        ch_sess.read_to_end(&mut out)?;

        println!("{}", str::from_utf8(&out)?);
        */

        Ok(())        
     
        
    }

    //Streams the data to and from the camera subsystem
    fn run_system_stream(&mut self) -> Result<(), anyhow::Error>{

        //Heightmap counter for saving the heightmaps
        let mut hmap_cnt = 0;


        //UDP setup----------
        //Open the local socket
        let data_stream = UdpSocket::bind("0.0.0.0:8080")?;

        //Connect to the remote socket
        data_stream.connect("192.168.55.1:8080")?;

        data_stream.set_read_timeout(Some(Duration::from_secs(120)))?;

        //Check the connection------------
        data_stream.send(b"CONNECT?")?;

        let mut udp_buf : [u8; 1024] = [0;1024];

        let n = data_stream.recv(&mut udp_buf)?;

        //If connection valid - do main loop
        if str::from_utf8(&udp_buf[..n])? == "YES"{

            println!("UDP connection confirmed...");

            //Get the heightmap width and height
            let hmap_size = Self::get_hmap_size(&data_stream)?;

            //Create the empty heightmap object with the specified size
            self.global_hmap = Heightmap::new(hmap_size[0], hmap_size[1]);

            //These match the bounds on the subsystem itself
            self.global_hmap.set_lower_coord_bounds([-0.17, -0.09]);
            self.global_hmap.set_upper_coord_bounds([0.90, 0.92]);
        

            println!("Global heightmap created - size W:{}-H:{}", self.global_hmap.width(), self.global_hmap.height());

            //Send the first empty heightmap to signal readiness
            self.heightmap_tx.send(self.global_hmap.clone());

        
            //Main loop
            loop{
                
                //Send the position/orientation
                if self.pos_ori_rx.has_changed()?{
                    //let curr_pos_ori = *self.pos_ori_rx.borrow_and_update();

                    let curr_pos_ori = *self.pos_ori_rx.borrow_and_update();

                    data_stream.send(format!("{},{},{},{},{},{},{}", curr_pos_ori[0], curr_pos_ori[1], curr_pos_ori[2], curr_pos_ori[3], curr_pos_ori[4], curr_pos_ori[5], curr_pos_ori[6]).as_bytes())?;

                    //println!("Pos updated");

                    //Set the heightmap
                    //self.recieve_local(&data_stream);
                    self.recieve_global(&data_stream)?;

                    //Save the heightmap to the test file - means the main thread can focus on controlling the robot
                    let fp = format!("{}/hmap_{}", self.hmap_fp, hmap_cnt);
                    println!("hmap saved: {}", fp);
                    self.global_hmap.save_to_file(&fp);

                    //Clone the heightmap to the main thread
                     if self.cntrl_rx.has_changed()? /*|| i > 1.0*/{
                        println!("Closing data stream...");
                        data_stream.send(b"CLOSE")?;
                        break;
                    }   
                    self.heightmap_tx.send(self.global_hmap.clone())?;

                    hmap_cnt += 1;


                }               
                
                //Check cntrl (i.e. close connection)
                if self.cntrl_rx.has_changed()? /*|| i > 1.0*/{
                    println!("Closing data stream...");
                    data_stream.send(b"CLOSE?")?;        
                    break;
                }          
            }

        }else{
            bail!("Failed to connect UDP stream");
        }




        Ok(())
    }


        
    

    //Get and decode the heightmap size
    fn get_hmap_size(data_stream : &UdpSocket) -> Result<[usize; 2], anyhow::Error>{

        let mut hmap_size_buf : [u8;9] = [0;9];

        data_stream.send(b"GLOBAL_SIZE?")?;

        let n_recv = data_stream.recv(&mut hmap_size_buf)?;

        let sz_tokens : Vec<&str> = str::from_utf8(&hmap_size_buf[..n_recv])?.split(",").collect();


        Ok([sz_tokens[0].parse()?, sz_tokens[1].parse()?])
    }




    ///Recieve the local heightmap scan
    fn recieve_local(&mut self, data_stream: &UdpSocket) -> Result<(), anyhow::Error> {
     

        println!("Recieving bounds");
        //Recieve the local map bounds
        let mut hmap_bnds : [u8;128] = [0;128];
        let n_recv = data_stream.recv(&mut hmap_bnds)?;
        
        let bnd_tokens : Vec<&str> = str::from_utf8(&hmap_bnds[..n_recv])?.split(",").collect();

        println!("Recieving size");
        //Recieve the local map width and height
        let mut hmap_size_buf : [u8;9] = [0;9];
        let n_recv = data_stream.recv(&mut hmap_size_buf)?;
        let sz_tokens : Vec<&str> = str::from_utf8(&hmap_size_buf[..n_recv])?.split(",").collect();

        //println!("{:?}", bnd_tokens);
        //println!("{:?}", sz_tokens);


        let mut buf = [0u8; 512];
        let mut bytes: Vec<u8> = Vec::new();

        println!("Waiting to receive the heightmap");

        let n = data_stream.recv(&mut buf)?;
        let no_of_packets: usize = str::from_utf8(&buf[..n])?.parse()?;
        println!("Expecting {} packets", no_of_packets);

        for _ in 0..no_of_packets {
            let n = data_stream.recv(&mut buf)?;
            bytes.extend_from_slice(&buf[..n]);
            data_stream.send(b"NEXT")?;
        }

        //Reconstruct the cells
        let cells: Vec<f32> = bytes
            .chunks_exact(4)
            .map(|c| f32::from_be_bytes([c[0], c[1], c[2], c[3]]))
            .collect();


        println!("Heightmap received");



        //Place the local map in the global map
        self.global_hmap.update_section_raw(cells, [sz_tokens[0].parse()?, sz_tokens[1].parse()?], [bnd_tokens[0].parse()?, bnd_tokens[1].parse()?,bnd_tokens[2].parse()?, bnd_tokens[3].parse()?])?;

        println!("Heightmap fit");


        Ok(())
    }





    ///Recieve the global heightmap scan
    fn recieve_global(&mut self, data_stream: &UdpSocket) -> Result<(), anyhow::Error> {
        let i_max = self.global_hmap.width();
        let j_max = self.global_hmap.height();

        let mut buf = [0u8; 512];
        let mut bytes: Vec<u8> = Vec::new();

        println!("Waiting to receive the heightmap");

        let n = data_stream.recv(&mut buf)?;
        let no_of_packets: usize = str::from_utf8(&buf[..n])?.parse()?;
        println!("Expecting {} packets", no_of_packets);

        for _ in 0..no_of_packets {
            let n = data_stream.recv(&mut buf)?;
            bytes.extend_from_slice(&buf[..n]);
            data_stream.send(b"NEXT")?;
        }

        let cells: Vec<f32> = bytes
            .chunks_exact(4)
            .map(|c| f32::from_be_bytes([c[0], c[1], c[2], c[3]]))
            .collect();

        //Check that all cells were recieved
        anyhow::ensure!(
            cells.len() == i_max * j_max,
            "expected {} cells, got {}", i_max * j_max, cells.len()
        );

        let mut total_cells = 0;
        for i in 0..i_max {
            for j in 0..j_max {
                self.global_hmap.set_cell_height(i, j, cells[total_cells])?;
                total_cells += 1;
            }
        }

        println!("Heightmap received");
        Ok(())
    }




    //Closes the remote session and consumes self
    pub fn close_connection(&mut self) -> Result<(), ssh2::Error> {

        self.ssh_sess.disconnect(Option::from(DisconnectCode::AuthCancelledByUser), "Manually closed connection", None)
    }

}