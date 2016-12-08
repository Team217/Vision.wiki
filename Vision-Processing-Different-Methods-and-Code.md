# Vision Processing Background
During our 2016 season multiple projects were done involving vision including [RoboRealm](http://www.roborealm.com/), [GRIP](https://github.com/WPIRoboticsProjects/GRIP), [OpenCV on a raspberry Pi 2/3](http://www.pyimagesearch.com/2015/02/23/install-opencv-and-python-on-your-raspberry-pi-2-and-b/), and OpenCV on the winbook. We did not fully investigate processing on the RoboRio using [RobotPy](https://github.com/robotpy) and OpenCV or using other coprocessor alternatives like the Jetson TK1,TKX, or windows compute stick. SOme of our hard work can still be refined in the future either by porting it to another coprocessor, updating code to use better methods of processing that would increase performance, or by changing the setup/method of communication.

#RoboRealm(what we used in 2016)
##What is it?
RoboRealm  is an application for use in machine vision, computer vision, image analysis, and robotic vision systems. Using an easy point and click interface, RoboRealm simplifies vision programming and allows you to easily experiment with many modules to achieve the desired result! We've compiled many image processing functions into a Windows (WinXP, Win7, Win8, Win10) based application that you can use with a webcam, TV Tuner, IP Camera, GenICam, Firewire, etc. Use RoboRealm to see the environment, process acquired images, analyze what needs to be done and send the needed signals to your hardware controllers.


##Wiring Diagram from 2016
![](http://s30.postimg.org/g29xgmldd/Roborealm_Wiring.jpg)

##General Setup Info
* For network tables on the coprocessor either in code or via network table settings in roborealm/grip set the ip to 10.2.17.2. give the roborio a static ip of 10.2.17.2,subnet of 255.255.255.0, and a gateway of 10.2.17.1(this can be done through the webdashboard and login as admin no password). Give the winbook or other coprocessor a static ip of 10.2.17.6(last number can be from 6-10 or 12-19), subnet of 255.255.255.0, and a gateway of 10.2.17.1 which can be done by changing ipv4 properties when connected via ethernet under network adapters in network settings on windows or by editing the config file on a linux-based system. If using an IP Camera set the ip to 10.2.17.11 with a subnet of 255.255.255.0.USB cameras need no such configuration as they will be hard wired to the coprocessorr. Note if using the Driver Station as a coprocessor set the static ip to 10.2.17.5 and the subnet to 255.0.0.0. 

* hot glue everything(or not if robot doesn't shake a lot 2016 it did though) but the usb to winbook that part electrical tape up.Note that you may want to leave the ethernet to radio unglued too as you will have to remove it at the start of each comp anyway. Also I highly recommend using a POE adapter to power the radio(ethernet is less likely to come out than a power cable shoutout to 254 who gave us one at worlds 2016).
* ensure exposure setting are good(read setting up winbook) for comps -5 to -7 is good howerver the darker the better s a good general rule.
* Winbooks don't have a lot of battery(2hrs) so either plug them into the vrm to charge or swap them out at competitions. What one can also do is have an extension cable in pits to charge the winbook exclusively on the robot.


##RoboRealm Pipeline to detect retro-reflective tape using a green led ring
These were our settings in 2016 and it worked decently, I would highly suggest playing around with things yourself though and would likely replace the rgb filter with the now available color threshold for roborealm). Also depending on lighting/game design an hsv or hsl filter may be more suitable, but more on all this later.
![](http://s18.postimg.org/yqsz5mill/Roborealm_pipeline.jpg)
![](http://s8.postimg.org/ke47vqfcl/Pipe1.jpg)
![](http://s15.postimg.org/xbhnuzc8b/Pipe2.jpg)
![](http://s7.postimg.org/p5ewvfqy3/Pipe3.jpg)
![](http://s9.postimg.org/w3qrj4wpr/Pipe4.jpg)
![](http://s11.postimg.org/n7ccrs1eb/Pipe6.jpg)
![](http://s8.postimg.org/9nl6nsr3p/Pipe5.jpg)

##CODE(with locations indicating where to put them and comments)
###Declare NetworkTable and declare/initialize some useful variables for VisionPID.(put all under Public)
`	

    std::shared_ptr<NetworkTable> table;//Declaration of NetworkTable

	float cogx = 0;//current location on x axis of tracked objects center of gravity
	float cogy = 0;//current location on y axis of tracked objects center of gravity
	float cumcogPIDError = 0;//cumulative error used in I of PID calculation of how far from center tracked object is
	float cogPIDError = 0;//error used in P of PID calculation of how far from center tracked object is

	float cogxP = 0.006;//P value used in x axis VisionPID
	float cogxI = 0.003;//I value used in x axisVisionPID
	float cogxTar = 160;//target we want the tracked object to be at in this case 160 as our image is 320 pixels across the x axis 160 is its center

	float PIDError = 0;//error used in P of normPID or y axis alignment
	float cumPIDError = 0;// cumulative error used in I of normPID for y axis alignment
`

###Initialize the NetworkTable(put under RobotInit)
'	

    table = NetworkTable::GetTable("SmartDashboard");//initializes NetworkTable
'

###Functions made for vision alignment(put anywhere that's not in an init or a periodic)
'	

    //PID for vision component
	float visionPID(float cogTar, float cogPos, float cogP, float cogI)
	{
		cogPIDError = cogTar - cogPos;
		cumcogPIDError += cogPIDError;
		float cogPIDPout;
		float cogPIDIout;
		float cogPIDSpeed;
		if (absVal(cogPIDError) > 20)
		{
			cogPIDPout = cogPIDError * cogP;
			cogPIDIout = cogPIDError * cogI;
		}
		else
		{
			cogPIDPout = cogPIDError * cogP * 2;
			cogPIDIout = cogPIDError * cogI * 2;
		}
		cogPIDSpeed = (cogPIDPout + cogPIDIout);
		if (absVal(cogPIDError) < 3)
		{
			cogPIDSpeed = 0;
		}
		printf("cogPIDError: %f\n", cogPIDError);
		printf("cogPIDSeed: %f\n", cogPIDSpeed);
		return (cogPIDSpeed);
	}

	//x axis vision alignment: rotate bot until its lined up
	void visionXAlign()
	{
		cogx = table->GetNumber("COG_X", 217);
		printf("cogx: %f", cogx);
		leftFrontCim->Set(-visionPID(cogxTar, cogx, cogxP, cogxI));
		leftBackCim->Set(-visionPID(cogxTar, cogx, cogxP, cogxI));
		rightFrontCim->Set(-visionPID(cogxTar, cogx, cogxP, cogxI));
		rightBackCim->Set(-visionPID(cogxTar, cogx, cogxP, cogxI));
	}

	//PID for anything-a basic PID in this case we used it for the hood
	float normPID(float myTar, float myPos, float myP, float myI)
	{
		PIDError = myTar + myPos;
		cumPIDError = PIDError;
		printf("hoodError: %f\n", PIDError);
		float PIDPout = PIDError * myP;
		float PIDIout = PIDError * myI;
		float PIDSpeed = (PIDPout + PIDIout);

		if (absVal(PIDError) < 5)
		{
			PIDSpeed = 0;
		}
		return (PIDSpeed);
	}

	//y axis vision alignment
	void visionYAlign()
	{
		cogy = table->GetNumber("COG_Y", 217);
		if (cogy < 28)//backed up to defenses at courtyard
		{
			hood->Set(normPID(580, hood->GetEncPosition(), .005, .0025));
		}
		else
			if (cogy < 55)
			{
				hood->Set(normPID(615, hood->GetEncPosition(), .005, .0025));
			}
			else
				if (cogy < 82)
				{
					hood->Set(normPID(648, hood->GetEncPosition(), .005, .0025));
				}
				else
					if (cogy < 109)
					{
						hood->Set(normPID(764, hood->GetEncPosition(), .005, .0025));
					}
					else
						if (cogy < 136)
						{
							hood->Set(normPID(864, hood->GetEncPosition(), .005, .0025));
						}
						else
							hood->Set(normPID(950, hood->GetEncPosition(), .005, .0025));

	}
'

##Troubleshoot(NOT JUST FOR ROBOREALM)
* Ensure the camera feed is going to the winbook to select camera source go to Options->Source and select the usb camera or if using camera properties double check that to ensure all the settings are right.
* If your aren't tracking the tape change values under the RGB threshold(hue or intensity) or alter the camera properties under exposure(set to auto and then back to a number between -5 and -7). At comps we actally reset exosure before every match to ensure it was god, but in reality you shouldn't have to do this.
* If you aren't getting any value on the winbbok ensure the network tables is hooked up(if it is the number of initial syncs will be one or more greater than the number of write failures under the message box).If this is not the case chances are your ip is wrong and go to roborio-217-frc.local to find the ethernet ip of the rio and ensure its the same static ip as what you have set in roborealm. Another thing to remember with network tables is to actually send your variables by putting them under the send parameter in network tables(this is why code is far easier to work with than a gui as it's much easier to visually check these things).
* If you see a split/multiple camera stream(you'll know it when you see it) delete and re-setup the camera properties. This occurs when someone accidentally changes the video format mid-stream and causes this odd bug.
* If vision is off by a large degree but everything seems to be working double check the camera resolution is set properly(searching for  center on a 320x240 is a different value than center on a 640x480) or better yet send resolution to the rio via network tables and have center calculations go off that value.
* Sometimes stuff happens(stuff gets unplugged and plugs back in, windows/roborealm fails,etc.) restart roborealm and if its still weird restart the winbook, and lastly if everything seems good but wont work restart the rio.
* If the robot is shaking back in forth this either means two things A.)your PID is off and it keeps passing the target or B.) you are in a "deadzone"(not really but its how I refer to it) which is a region where there are two targets very close to each other and are a similar size thus as you rotate towards target 1 you start tracking target 2 and this alternates indefinitely. To fix B you can either make conditions in your code to avoid this issue or just adjust PID as B can also result from A.

#GRIP
I mean its basically a light-weight version of roborealm but with way more to offer in terms of deployment oprions. It can be run on the driver station, on the roborio, or on a raspberry pi. The pipeline is very similar to roborealm so use that for guidance.

#OpenCV on Computer(mix with info from raspberry pi 2 for Jetson TK1)
In an attempt to write the code that would most likely go on a Jetson TK1 we made a replica of our roborealm pipeline in OpenCV in both Python and C++. Currently Python is the only one we got fully working in the sense that it would detect the retro-reflective tape, determine its position, and upload the x and y coordinates to Network tables(SmartDashboard). [the issue was that the NetworkTable library for C++ was giving us issues on the PI nothing wrong with the processing). This was accomplished utilizing the pynetworktables library and setting the computer to client mode. Similarly a test python script was created to ensure data was sent to the tables which is provided below under network tables tester,to use it just set the ip/hostname to 127.0.0.1(localhost) and run both programs at the same time. When using for competitions the tester script is obviously not needed and instead the receiving code would be written on the robot using all the static ips and subnets discussed under roborealm for the robot and coprocessor.

###Our setup
On your favorite windows 64bit laptop(you can do it on other OSs but this is a windows walkthrough),
* install visual studio 2015 with C++ and Python(Community is fine) 
* install Python 3.4.0
* go to http://www.lfd.uci.edu/~gohlke/pythonlibs/#opencv
* download opencv, numpy and scipy
* opencv_python-3.1.0-cp34-none-win_amd64.whl(as of 3/4/16)//for all these just use the latest versions
* scipy‑0.17.0‑cp34‑none‑win_amd64.whl(as of 3/4/16)
* numpy-1.11.0+mkl-cp34-cp34m-win_amd64.whl(as of 4/6/16)
* throw all these files under C:\Python34\Scripts
* open command prompt as administrator
* change directory like "cd C:\Python34\Scripts"
* copy and paste this "python -m pip install -U pip"(without quotes) press enter
* then install the libraries copy and paste this(without quotes) press enter after each one
* "pip install opencv_python-3.1.0-cp34-none-win_amd64.whl"
* "pip install scipy‑0.17.0‑cp34‑none‑win_amd64.whl "
* "pip install numpy‑1.11.0+mkl‑cp34‑none‑win_amd64.whl"
* "pip install pynetworktables"
* Done if all is good go open visual studios create a new python project,python application, under solutions explorer->python environment->python 64bit 3.4-> should be all the files you need

#Our Setup for running on winbook
* install Python 3.4.0
* go to http://www.lfd.uci.edu/~gohlke/pythonlibs/#opencv
* download opencv, numpy and scipy
* opencv_python-3.1.0-cp34-none-win_32.whl(as of 3/4/16)//once again use latest stuff
* scipy‑0.17.0‑cp34‑none‑win_32.whl(as of 3/4/16)
* numpy‑1.10.4+mkl‑cp34‑none‑win_32.whl(as of 3/4/16)
* throw all these files under C:\Python34\Scripts
* open command prompt as administrator
* change directory like "cd C:\Python34\Scripts"
* copy and paste this "python -m pip install -U pip"(without quotes) press enter
* then install the libraries copy and paste this(without quotes) press enter after each one
* "pip install opencv_python-3.1.0-cp34-none-win_32.whl"
* "pip install scipy‑0.17.0‑cp34‑none‑win_32.whl "
* "pip install numpy‑1.10.4+mkl‑cp34‑none‑win_32.whl"
* "pip install pynetworktables"

###Python code-vision processing(replace (backslash)# with #)[note: if theres error its just bc of differing versions of opencv best way to fix these is just google "how to do x in opencv for python" where x is whatever I stated in the comments.]
'

    import cv2
    import numpy as np
    from networktables import NetworkTable
    import logging
    logging.basicConfig(level=logging.DEBUG)

    \# network table setup
    NetworkTable.setIPAddress("10.2.17.2")#127.0.0.1 with tester program
    NetworkTable.setClientMode()
    NetworkTable.initialize()
    sd = NetworkTable.getTable("SmartDashboard")

    \# VideoCapture webcam id=0,1,2,3...
    vc = cv2.VideoCapture(0)#capture webcam feed

    \# try to get the first frame
    if vc.isOpened():
        rval, src = vc.read()#read webcam feed
    else:
        rval = False

    \#Loop to process video
    while rval:
        rval, src = vc.read()#camera feed
        \#src = cv2.imread("C:/Users/stephen/Desktop/TC/2016/Grip/RealFullField/RealFullField/278.jpg")#image file

        \# convert the image to grayscale and threshold it
        gray = cv2.cvtColor(src, cv2.COLOR_BGR2GRAY)
        \#cv2.imshow("gray",gray)
        ret,thr = cv2.threshold(gray,120,255,0)#rgb threshold
        \#cv2.imshow("thr",thr)

        \# find the contours and keep the largest one
        (_,cnts, _) = cv2.findContours(thr, cv2.RETR_LIST, cv2.CHAIN_APPROX_SIMPLE)
        c = max(cnts, key = cv2.contourArea)

        \# draw bounding recangle
        x,y,w,h = cv2.boundingRect(c)
        cv2.rectangle(src,(x,y),(x+w,y+h),(0,255,0),2)

        \# send to network tables
        print('SendingX... ', (x+w/2))
        sd.putNumber('COG_X', (x+w/2))
        print('SendingY... ', (y+h/2))
        sd.putNumber('COG_Y', (y+h/2))
    
        \# display image
        cv2.imshow("src", src)

        \# escape key: ESC
        key = cv2.waitKey(20)
        if key == 27: 
            break

    \# close the window and releases camera
    cv2.destroyAllWindows()
    vc.release()
'

###Python code-network table tester
'

    import time
    from networktables import NetworkTable
    import logging
    logging.basicConfig(level=logging.DEBUG)

    sd = NetworkTable.getTable("SmartDashboard")

    while True:#all this is to mimic a robot nd ensure you are getting values
        try:
            print('cogx:', sd.getNumber('COG_X'))
        except KeyError:
            print('cogx: N/A')
        try:
            print('cogy:', sd.getNumber('COG_Y'))
        except KeyError:
            print('cogy: N/A')

        time.sleep(1)
        key = cv2.waitKey(20)
        if key == 27: 
            break
'

#OpenCV on Raspberry Pi 2
Code is same as above, process of installing it differs however. Instructions for installing [Here](http://www.pyimagesearch.com/2015/07/27/installing-opencv-3-0-for-both-python-2-7-and-python-3-on-your-raspberry-pi-2/)  

#OpenCV on RoboRio
One could possibly use the above C++ code on the roborio by including the opencv libraries in eclipse and on the roborio itself. The other option is to place the python code onto the roborio and use robotpy.



