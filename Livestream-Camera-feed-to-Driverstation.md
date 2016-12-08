#Livestreaming
We used USB cameras in 2016 that are UVC compatible. With these cameras we were able to send a video stream from one of the cameras to the driverstation so drivers could see despite their field of vision being obstructed. For more info on code open up the robot C++ example SimpleVision and IntermediateVision when creating a new project.

##General Setup/ Information
1. Plug a USB UVC compatible camera into the usb slot on the roborio.
2. Go to roborio-217-frc.local and scroll down until you see a spot labeled camera or usb device
3. Click on it and it will give you its camID (cam0,cam1,cam2,etc)

* Upon plugging a camera in and turning the roborio on that camera gets assigned its id, this id is remembered by the roborio until it is reformatted as such using a different camera will result in a different id given to it.
* Microsoft Lifecam HD3000 has known exposure issues when used with the roborio, try not to use them else you may get a completely white screen. This normally occurs after considerable wear and tear so they may last for the season, but that is it. Personally I like the creative live cam chat with a cheap wide-angle lens(the kind you put over a smartphone camera) hot glued to it.
* The code below works with the default FRC PC Dashboard and SmartDashboard(*so-so don't know why)


##Code

###Declare(put under public)
'

	IMAQdxSession session;//the session the camera uses to stream
	Image *frame;// a single image frame(think what fps means)
	IMAQdxError imaqError;//image acquisition error, used to state if everything is working
'

###Initialize(put under RobotInit)
'

	frame = imaqCreateImage(IMAQ_IMAGE_RGB, 0);// create a RGB image
	//the camera name (ex "cam0") can be found through the roborio web interface
    imaqError = IMAQdxOpenCamera("cam0", IMAQdxCameraControlModeController, &session);//open the camera up to the network
	if(imaqError != IMAQdxErrorSuccess)//checks if camera opened 
    {
		DriverStation::ReportError("IMAQdxOpenCamera error: " + std::to_string((long)imaqError) + "\n");
	}
	imaqError = IMAQdxConfigureGrab(session);
	if(imaqError != IMAQdxErrorSuccess)//checks if session is good 
    {
		DriverStation::ReportError("IMAQdxConfigureGrab error: " + std::to_string((long)imaqError) + "\n");
	}
'

###Start the acquisition(put under TeleopInit so it begins in teleop)
'

	IMAQdxStartAcquisition(session);//starts session
'

###Display image and draw stuff(put under TeleopPeriodic)
'

	IMAQdxGrab(session, frame, true, NULL);//grabs frame
	if(imaqError != IMAQdxErrorSuccess) //checks if grab is good
    {
		DriverStation::ReportError("IMAQdxGrab error: " + std::to_string((long)imaqError) + "\n");
	} 
    else 
    {
		imaqDrawShapeOnImage(frame, frame, { 10, 10, 100, 100 }, DrawMode::IMAQ_DRAW_VALUE, ShapeMode::IMAQ_SHAPE_OVAL, 0.0f);//draw a oval on the frame
		CameraServer::GetInstance()->SetImage(frame);//sendimage frame to dashboad 
	}
'

#2 Camera toggle
During our Buckeye competition(first competition of 2016) we were saddened to learn that due to a misunderstanding of the FMS our vision processing did not work(thankfully it was all right as rain by our next comp), so we quickly hashed together a working(although very slow fps) dual camera toggle code. We ended up not really using it in favor of a faster single fps camera stream but it may be helpful in the future, especially if someone rewrites it to make it have a decent fps.

##Code

###Declaration of necessary objects(Under Public)
`


	Joystick *driver;
	//livestream
	IMAQdxSession sessionCam0;
	IMAQdxSession sessionCam1;

	Image *frameCam0;
	Image *frameCam1;

	IMAQdxError imaqError;
`

###Initialization of necessary objects(under RobotInit)
'
		

	frameCam0 = imaqCreateImage(IMAQ_IMAGE_RGB, 0);
		frameCam1 = imaqCreateImage(IMAQ_IMAGE_RGB, 0);
		driver = new Joystick(0);
'

###Logic for Camera Toggle(under TeleopPeriodic)
'
		

	bool cam0Latched = false;
		bool cam1Latched = false;
		bool cam1FirstTime = true;
		bool cam0FirstTime = true;

		if (driver->GetRawButton(4) || cam0Latched)
		{
			if (cam1Latched)
			{
				if (StopCamera(1))
				{
					StartCamera(0);
					cam0FirstTime = false;
					cam1Latched = false;
				}
			}

			if (cam0FirstTime)
			{
				if (StartCamera(0))
				{
					cam0FirstTime = false;
				}

			}

			imaqError = IMAQdxGrab(sessionCam0, frameCam0, true, NULL);
			if (imaqError != IMAQdxErrorSuccess)
			{
				DriverStation::ReportError("cam0 IMAQdxGrab error: " + std::to_string((long) imaqError) + "\n");
			}
			else
			{
				CameraServer::GetInstance()->SetImage(frameCam0);
			}
			cam0Latched = true;
		}

		if (driver->GetRawButton(6) || cam1Latched)
		{
			// stop image acquisition
			if (cam0Latched)
			{
				if (StopCamera(0))
				{
					StartCamera(1);
					cam1FirstTime = false;
					cam0Latched = false;
				}
			}

			if (cam1FirstTime)
			{
				if (StartCamera(1))
				{
					cam1FirstTime = false;
				}

			}

			imaqError = IMAQdxGrab(sessionCam1, frameCam1, true, NULL);
			if (imaqError != IMAQdxErrorSuccess)
			{
				DriverStation::ReportError("cam0 IMAQdxGrab error: " + std::to_string((long) imaqError) + "\n");
			}
			else
			{
				CameraServer::GetInstance()->SetImage(frameCam1);
			}
			cam1Latched = true;

		}
		// stop image acquisition

		if (driver->GetRawButton(4) || cam1Latched)//swap controls
		{
			StopCamera(1);
		}
		if (driver->GetRawButton(6) || cam0Latched)
		{
			StopCamera(0);
		}
'

###Functions for starting and stopping
'


	bool StopCamera(int cameraNum)
	{
		if (cameraNum == 1)
		{
			// stop image acquisition
			IMAQdxStopAcquisition(sessionCam1);
			//the camera name (ex "cam0") can be found through the roborio web interface
			imaqError = IMAQdxCloseCamera(sessionCam1);
			if (imaqError != IMAQdxErrorSuccess)
			{
				DriverStation::ReportError("cam1 IMAQdxCloseCamera error: " + std::to_string((long) imaqError) + "\n");
				return (false);
			}
		}
		else if (cameraNum == 0)
		{
			IMAQdxStopAcquisition(sessionCam0);
			imaqError = IMAQdxCloseCamera(sessionCam0);
			if (imaqError != IMAQdxErrorSuccess)
			{
				DriverStation::ReportError("cam0 IMAQdxCloseCamera error: " + std::to_string((long) imaqError) + "\n");
				return (false);
			}

		}
		return (true);
	}

	bool StartCamera(int cameraNum)
	{
		if (cameraNum == 1)
		{
			imaqError = IMAQdxOpenCamera("cam1", IMAQdxCameraControlModeController, &sessionCam1);
			if (imaqError != IMAQdxErrorSuccess)
			{
				DriverStation::ReportError("cam1 IMAQdxOpenCamera error: " + std::to_string((long) imaqError) + "\n");
				return (false);
			}
			imaqError = IMAQdxConfigureGrab(sessionCam1);
			if (imaqError != IMAQdxErrorSuccess)
			{
				DriverStation::ReportError("cam1 IMAQdxConfigureGrab error: " + std::to_string((long) imaqError) + "\n");
				return (false);
			}
			// acquire images
			IMAQdxStartAcquisition(sessionCam1);

		}
		else if (cameraNum == 0)
		{
			imaqError = IMAQdxOpenCamera("cam0", IMAQdxCameraControlModeController, &sessionCam0);
			if (imaqError != IMAQdxErrorSuccess)
			{
				DriverStation::ReportError("cam0 IMAQdxOpenCamera error: " + std::to_string((long) imaqError) + "\n");
				return (false);
			}
			imaqError = IMAQdxConfigureGrab(sessionCam0);
			if (imaqError != IMAQdxErrorSuccess)
			{
				DriverStation::ReportError("cam0 IMAQdxConfigureGrab error: " + std::to_string((long) imaqError) + "\n");
				return (false);
			}
			// acquire images
			IMAQdxStartAcquisition(sessionCam0);

		}
		return (true);
	}
'