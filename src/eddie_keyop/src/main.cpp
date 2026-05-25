#include <X11/Xlib.h>
#include <X11/XKBlib.h>

#include "keyop.h"

int main(int argc, char **argv) {
	ros::init(argc, argv, "eddie_keyop_node");
	ros::NodeHandle nh;
	ros::NodeHandle private_nh("~");
	eddie_keyop::Keyop keyop;
	keyop.init(nh, private_nh);

	Display* display;
	display = XOpenDisplay(NULL);
	if(display == NULL)
	{
		return 0;
	}

	Visual* visual;
	visual = DefaultVisual(display, 0);
	if(visual == NULL)
	{
		return 0;
	}

	int blackColor = BlackPixel(display, DefaultScreen(display));
    int whiteColor = WhitePixel(display, DefaultScreen(display));

	Window w = XCreateSimpleWindow(
		display,
		DefaultRootWindow(display),
		0,
		0,
		300,
		200,
		0,
		0,
		0
		);

	XSelectInput(display, w, KeyPressMask | KeyReleaseMask );

	XMapWindow(display, w);

	GC gc = XCreateGC(display, w, 0, NULL);

	XSetForeground(display, gc, whiteColor);

	XkbSetDetectableAutoRepeat(display, true, NULL);

	int w_keycode = XKeysymToKeycode(display, 'W'); //25;
	int s_keycode = XKeysymToKeycode(display, 'S'); //39;
	int a_keycode = XKeysymToKeycode(display, 'A'); //38;
	int d_keycode = XKeysymToKeycode(display, 'D'); //40;
	int x_keycode = XKeysymToKeycode(display, 'X'); //53;

	ROS_INFO("Press 'W', 'A', 'S' or 'D' to drive around or 'X' to close.");

	bool running = true;

	while(running)
	{
		XFlush(display);

		while (XPending(display) > 0)
		{

		    XEvent e;
		    XNextEvent(display, &e);

		    if(e.type == KeyPress) {

		    	int keycode = e.xkey.keycode;

		    	if (keycode == w_keycode)
		    	{
		    		//ROS_INFO("w down");
		    		keyop.onWDown();
		    	}
		    	else if (keycode == a_keycode)
		    	{
		    		//ROS_INFO("a down");
		    		keyop.onADown();
		    	}
		    	else if (keycode == s_keycode)
		    	{
		    		//ROS_INFO("s down");
		    		keyop.onSDown();
		    	}
		    	else if (keycode == d_keycode)
		    	{
		    		//ROS_INFO("d down");
		    		keyop.onDDown();
		    	}
		    }
		    if(e.type == KeyRelease)
		    {
		    	int keycode = e.xkey.keycode;

		    	if (keycode == w_keycode)
		    	{
		    		//ROS_INFO("w up");
		    		keyop.onWUp();
		    	}
		    	else if (keycode == a_keycode)
		    	{
		    		//ROS_INFO("a up");
		    		keyop.onAUp();
		    	}
		    	else if (keycode == s_keycode)
		    	{
		    		//ROS_INFO("s up");
		    		keyop.onSUp();
		    	}
		    	else if (keycode == d_keycode)
		    	{
		    		//ROS_INFO("d up");
		    		keyop.onDUp();
		    	}
		    	else if (keycode == x_keycode)
		    	{
		    		running = false;
		    	}
		    }
	    }

	    keyop.update();

	    usleep(10000);
	}
	
	return 0;
}