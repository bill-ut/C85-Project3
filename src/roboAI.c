/**************************************************************************
  CSC C85 - UTSC RoboSoccer AI core

  This file is where the actual planning is done and commands are sent
  to the robot.

  Please read all comments in this file, and add code where needed to
  implement your game playing logic. 

  Things to consider:

  - Plan - don't just react
  - Use the heading vectors!
  - Mind the noise (it's everywhere)
  - Try to predict what your oponent will do
  - Use feedback from the camera

  What your code should not do: 

  - Attack the opponent, or otherwise behave aggressively toward the
    oponent
  - Hog the ball (you can kick it, push it, or leave it alone)
  - Sit at the goal-line or inside the goal
  - Run completely out of bounds

  AI scaffold: Parker-Lee-Estrada, Summer 2013

  EV3 Version 2.0 - Updated Jul. 2022 - F. Estrada
***************************************************************************/

#include "roboAI.h"			// <--- Look at this header file!
extern int sx;              // Get access to the image size from the imageCapture module
extern int sy;
int laggy=0;

/**************************************************************
 * Display List Management
 * 
 * The display list head is kept as a pointer inside the A.I. 
 * data structure. Initially NULL (of course). It works like
 * any other linked list - anytime you add a graphical marker
 * it's added to the list, the imageCapture code loops over
 * the list and draws any items in there.
 * 
 * The list IS NOT CLEARED between frames (so you can display
 * things like motion paths that go over mutiple frames).
 * Your code will need to call clearDP() when you want this
 * list cleared.
 * 
 * ***********************************************************/
struct displayList *addPoint(struct displayList *head, int x, int y, double R, double G, double B)
{
  struct displayList *newNode;
  newNode=(struct displayList *)calloc(1,sizeof(struct displayList));
  if (newNode==NULL)
  {
    fprintf(stderr,"addPoint(): Out of memory!\n");
    return head;
  }
  newNode->type=0;
  newNode->x1=x;
  newNode->y1=y;
  newNode->x2=-1;
  newNode->y2=-1;
  newNode->R=R;
  newNode->G=G;
  newNode->B=B;
  
  newNode->next=head;
  return(newNode);
}

struct displayList *addLine(struct displayList *head, int x1, int y1, int x2, int y2, double R, double G, double B)
{
  struct displayList *newNode;
  newNode=(struct displayList *)calloc(1,sizeof(struct displayList));
  if (newNode==NULL)
  {
    fprintf(stderr,"addLine(): Out of memory!\n");
    return head;
  }
  newNode->type=1;
  newNode->x1=x1;
  newNode->y1=y1;
  newNode->x2=x2;
  newNode->y2=y2;
  newNode->R=R;
  newNode->G=G;
  newNode->B=B;
  newNode->next=head;
  return(newNode);  
}

struct displayList *addVector(struct displayList *head, int x1, int y1, double dx, double dy, int length, double R, double G, double B)
{
  struct displayList *newNode;
  double l;
  
  l=sqrt((dx*dx)+(dy*dy));
  dx=dx/l;
  dy=dy/l;
  
  newNode=(struct displayList *)calloc(1,sizeof(struct displayList));
  if (newNode==NULL)
  {
    fprintf(stderr,"addVector(): Out of memory!\n");
    return head;
  }
  newNode->type=1;
  newNode->x1=x1;
  newNode->y1=y1;
  newNode->x2=x1+(length*dx);
  newNode->y2=y1+(length*dy);
  newNode->R=R;
  newNode->G=G;
  newNode->B=B;
  newNode->next=head;
  return(newNode);
}

struct displayList *addCross(struct displayList *head, int x, int y, int length, double R, double G, double B)
{
  struct displayList *newNode;
  newNode=(struct displayList *)calloc(1,sizeof(struct displayList));
  if (newNode==NULL)
  {
    fprintf(stderr,"addLine(): Out of memory!\n");
    return head;
  }
  newNode->type=1;
  newNode->x1=x-length;
  newNode->y1=y;
  newNode->x2=x+length;
  newNode->y2=y;
  newNode->R=R;
  newNode->G=G;
  newNode->B=B;
  newNode->next=head;
  head=newNode;

  newNode=(struct displayList *)calloc(1,sizeof(struct displayList));
  if (newNode==NULL)
  {
    fprintf(stderr,"addLine(): Out of memory!\n");
    return head;
  }
  newNode->type=1;
  newNode->x1=x;
  newNode->y1=y-length;
  newNode->x2=x;
  newNode->y2=y+length;
  newNode->R=R;
  newNode->G=G;
  newNode->B=B;
  newNode->next=head;
  return(newNode);
}

struct displayList *clearDP(struct displayList *head)
{
  struct displayList *q;
  while(head)
  {
      q=head->next;
      free(head);
      head=q;
  }
  return(NULL);
}

/**************************************************************
 * End of Display List Management
 * ***********************************************************/

/*************************************************************
 * Blob identification and tracking
 * ***********************************************************/

struct blob *id_coloured_blob2(struct RoboAI *ai, struct blob *blobs, int col)
{
 /////////////////////////////////////////////////////////////////////////////
 // This function looks for and identifies a blob with the specified colour.
 // It uses the hue and saturation values computed for each blob and tries to
 // select the blob that is most like the expected colour (red, green, or blue)
 //
 // If you find that tracking of blobs is not working as well as you'd like,
 // you can try to improve the matching criteria used in this function.
 // Remember you also have access to shape data and orientation axes for blobs.
 //
 // Inputs: The robot's AI data structure, a list of blobs, and a colour target:
 // Colour parameter: 0 -> Blue bot
 //                   1 -> Red bot
 //                   2 -> Yellow ball
 // Returns: Pointer to the blob with the desired colour, or NULL if no such
 // 	     blob can be found.
 /////////////////////////////////////////////////////////////////////////////

 struct blob *p, *fnd;
 double vr_x,vr_y,maxfit,mincos,dp;
 double vb_x,vb_y,fit;
 double maxsize=0;
 double maxgray;
 int grayness;
 int i;
 static double Mh[4]={-1,-1,-1,-1};
 static double mx0,my0,mx1,my1,mx2,my2;
 FILE *f;
 
 // Import calibration data from file - this will contain the colour values selected by
 // the user in the U.I.
 if (Mh[0]==-1)
 {
  f=fopen("colours.dat","r");
  if (f!=NULL)
  {
   fread(&Mh[0],4*sizeof(double),1,f);
   fclose(f);
   mx0=cos(Mh[0]);
   my0=sin(Mh[0]);
   mx1=cos(Mh[1]);
   my1=sin(Mh[1]);
   mx2=cos(Mh[2]);
   my2=sin(Mh[2]);
  }
 }

 if (Mh[0]==-1)
 {
     fprintf(stderr,"roboAI.c :: id_coloured_blob2(): No colour calibration data, can not ID blobs. Please capture colour calibration data on the U.I. first\n");
     return NULL;
 }
 
 maxfit=.025;                                             // Minimum fitness threshold
 mincos=.9;                                               // Threshold on colour angle similarity
 maxgray=.25;                                             // Maximum allowed difference in colour
                                                          // to be considered gray-ish (as a percentage
                                                          // of intensity)

 // The reference colours here are in the HSV colourspace, we look at the hue component, which is a
 // defined within a colour-wheel that contains all possible colours. Hence, the hue component
 // is a value in [0 360] degrees, or [0 2*pi] radians, indicating the colour's location on the
 // colour wheel. If we want to detect a different colour, all we need to do is figure out its
 // location in the colour wheel and then set the angles below (in radians) to that colour's
 // angle within the wheel.
 // For reference: Red is at 0 degrees, Yellow is at 60 degrees, Green is at 120, and Blue at 240.

  // Agent IDs are as follows: 0 : blue bot,  1 : red bot, 2 : yellow ball
  if (col==0) {vr_x=mx0; vr_y=my0;}                                                    
  else if (col==1) {vr_x=mx1; vr_y=my1;}
  else if (col==2) {vr_x=mx2; vr_y=my2;}

 // In what follows, colours are represented by a unit-length vector in the direction of the
 // hue for that colour. Similarity between two colours (e.g. a reference above, and a pixel's
 // or blob's colour) is measured as the dot-product between the corresponding colour vectors.
 // If the dot product is 1 the colours are identical (their vectors perfectly aligned), 
 // from there, the dot product decreases as the colour vectors start to point in different
 // directions. Two colours that are opposite will result in a dot product of -1.
 
 p=blobs;
 while (p!=NULL)
 { 
  if (p->size>maxsize) maxsize=p->size;
  p=p->next;
 }

 p=blobs;
 fnd=NULL;
 while (p!=NULL)
 {
  // Normalization and range extension
  vb_x=cos(p->H);
  vb_y=sin(p->H);

  dp=(vb_x*vr_x)+(vb_y*vr_y);                                       // Dot product between the reference color vector, and the
                                                                    // blob's color vector.

  fit=dp*p->S*p->S*(p->size/maxsize);                               // <<< --- This is the critical matching criterion.
                                                                    // * THe dot product with the reference direction,
                                                                    // * Saturation squared
                                                                    // * And blob size (in pixels, not from bounding box)
                                                                    // You can try to fine tune this if you feel you can
                                                                    // improve tracking stability by changing this fitness
                                                                    // computation

  // Check for a gray-ish blob - they tend to give trouble
  grayness=0;
  if (fabs(p->R-p->G)/p->R<maxgray&&fabs(p->R-p->G)/p->G<maxgray&&fabs(p->R-p->B)/p->R<maxgray&&fabs(p->R-p->B)/p->B<maxgray&&\
      fabs(p->G-p->B)/p->G<maxgray&&fabs(p->G-p->B)/p->B<maxgray) grayness=1;
  
  if (fit>maxfit&&dp>mincos&&grayness==0)
  {
   fnd=p;
   maxfit=fit;
  }
  
  p=p->next;
 }

 return(fnd);
}

void track_agents(struct RoboAI *ai, struct blob *blobs)
{
 ////////////////////////////////////////////////////////////////////////
 // This function does the tracking of each agent in the field. It looks
 // for blobs that represent the bot, the ball, and our opponent (which
 // colour is assigned to each bot is determined by a command line
 // parameter).
 // It keeps track within the robot's AI data structure of multiple 
 // parameters related to each agent:
 // - Position
 // - Velocity vector. Not valid while rotating, but possibly valid
 //   while turning.
 // - Motion direction vector. Not valid
 //   while rotating - possibly valid while turning
 // - Heading direction - vector obtained from the blob shape, it is
 //   correct up to a factor of (-1) (i.e. it may point backward w.r.t.
 //   the direction your bot is facing). This vector remains valid
 //   under rotation.
 // - Pointers to the blob data structure for each agent
 //
 // This function will update the blob data structure with the velocity
 // and heading information from tracking. 
 //
 // NOTE: If a particular agent is not found, the corresponding field in
 //       the AI data structure (ai->st.ball, ai->st.self, ai->st.opp)
 //       will remain NULL. Make sure you check for this before you 
 //       try to access an agent's blob data! 
 //
 // In addition to this, if calibration data is available then this
 // function adjusts the Y location of the bot and the opponent to 
 // adjust for perspective projection error. See the handout on how
 // to perform the calibration process.
 //
 // This function receives a pointer to the robot's AI data structure,
 // and a list of blobs.
 //
 // You can change this function if you feel the tracking is not stable.
 // First, though, be sure to completely understand what it's doing.
 /////////////////////////////////////////////////////////////////////////

 struct blob *p;
 double mg,vx,vy,pink,doff,dmin,dmax,adj;
 
 // Reset ID flags and agent blob pointers
 ai->st.ballID=0;
 ai->st.selfID=0;
 ai->st.oppID=0;
 ai->st.ball=NULL;			// Be sure you check these are not NULL before
 ai->st.self=NULL;			// trying to access data for the ball/self/opponent!
 ai->st.opp=NULL;
 
 // Find the ball
 p=id_coloured_blob2(ai,blobs,2);
 if (p)
 {
  ai->st.ball=p;			// New pointer to ball
  ai->st.ballID=1;			// Set ID flag for ball (we found it!)
  ai->st.bvx=p->cx-ai->st.old_bcx;	// Update ball velocity in ai structure and blob structure
  ai->st.bvy=p->cy-ai->st.old_bcy;
  ai->st.ball->vx=ai->st.bvx;
  ai->st.ball->vy=ai->st.bvy;
  ai->st.bdx=p->dx;
  ai->st.bdy=p->dy;

  ai->st.old_bcx=p->cx; 		// Update old position for next frame's computation
  ai->st.old_bcy=p->cy;
  ai->st.ball->idtype=3;

  vx=ai->st.bvx;			// Compute motion direction (normalized motion vector)
  vy=ai->st.bvy;
  mg=sqrt((vx*vx)+(vy*vy));
  if (mg>NOISE_VAR)			// Update heading vector if meaningful motion detected
  {
   vx/=mg;
   vy/=mg;
   ai->st.bmx=vx;
   ai->st.bmy=vy;
  }
  else
  {
    ai->st.bmx=0;
    ai->st.bmy=0;
  }
  ai->st.ball->mx=ai->st.bmx;
  ai->st.ball->my=ai->st.bmy;
 }
 else {
  ai->st.ball=NULL;
 }
 
 // ID our bot - the colour is set from commane line, 0=Blue, 1=Red
 p=id_coloured_blob2(ai,blobs,ai->st.botCol);
 if (p!=NULL&&p!=ai->st.ball)
 {
  ai->st.self=p;			// Update pointer to self-blob
  ai->st.selfID=1;
  ai->st.svx=p->cx-ai->st.old_scx;
  ai->st.svy=p->cy-ai->st.old_scy;
  ai->st.self->vx=ai->st.svx;
  ai->st.self->vy=ai->st.svy;
  ai->st.sdx=p->dx;
  ai->st.sdy=p->dy;

  vx=ai->st.svx;
  vy=ai->st.svy;
  mg=sqrt((vx*vx)+(vy*vy));
//  printf("--->    Track agents(): d=[%lf, %lf], [x,y]=[%3.3lf, %3.3lf], old=[%3.3lf, %3.3lf], v=[%2.3lf, %2.3lf], motion=[%2.3lf, %2.3lf]\n",ai->st.sdx,ai->st.sdy,ai->st.self->cx,ai->st.self->cy,ai->st.old_scx,ai->st.old_scy,vx,vy,vx/mg,vy/mg);
  if (mg>NOISE_VAR)
  {
   vx/=mg;
   vy/=mg;
   ai->st.smx=vx;
   ai->st.smy=vy;
  }
  else
  {
   ai->st.smx=0;
   ai->st.smy=0;
  }
  ai->st.self->mx=ai->st.smx;
  ai->st.self->my=ai->st.smy;
  ai->st.old_scx=p->cx; 
  ai->st.old_scy=p->cy;
  ai->st.self->idtype=1;
 }
 else ai->st.self=NULL;

 // ID our opponent - whatever colour is not botCol
 if (ai->st.botCol==0) p=id_coloured_blob2(ai,blobs,1);
 else p=id_coloured_blob2(ai,blobs,0);
 if (p!=NULL&&p!=ai->st.ball&&p!=ai->st.self)
 {
  ai->st.opp=p;	
  ai->st.oppID=1;
  ai->st.ovx=p->cx-ai->st.old_ocx;
  ai->st.ovy=p->cy-ai->st.old_ocy;
  ai->st.opp->vx=ai->st.ovx;
  ai->st.opp->vy=ai->st.ovy;
  ai->st.odx=p->dx;
  ai->st.ody=p->dy;

  ai->st.old_ocx=p->cx; 
  ai->st.old_ocy=p->cy;
  ai->st.opp->idtype=2;

  vx=ai->st.ovx;
  vy=ai->st.ovy;
  mg=sqrt((vx*vx)+(vy*vy));
  if (mg>NOISE_VAR)
  {
   vx/=mg;
   vy/=mg;
   ai->st.omx=vx;
   ai->st.omy=vy;
  }
  else
  {
   ai->st.omx=0;
   ai->st.omy=0;
  }
  ai->st.opp->mx=ai->st.omx;
  ai->st.opp->my=ai->st.omy;
 }
 else ai->st.opp=NULL;

}

void id_bot(struct RoboAI *ai, struct blob *blobs)
{
 ///////////////////////////////////////////////////////////////////////////////
 // ** DO NOT CHANGE THIS FUNCTION **
 // This routine calls track_agents() to identify the blobs corresponding to the
 // robots and the ball. It commands the bot to move forward slowly so heading
 // can be established from blob-tracking.
 //
 // NOTE 1: All heading estimates, velocity vectors, position, and orientation
 //         are noisy. Remember what you have learned about noise management.
 //
 // NOTE 2: Heading and velocity estimates are not valid while the robot is
 //         rotating in place (and the final heading vector is not valid either).
 //         To re-establish heading, forward/backward motion is needed.
 //
 // NOTE 3: However, you do have a reliable orientation vector within the blob
 //         data structures derived from blob shape. It points along the long
 //         side of the rectangular 'uniform' of your bot. It is valid at all
 //         times (even when rotating), but may be pointing backward and the
 //         pointing direction can change over time.
 //
 // You should *NOT* call this function during the game. This is only for the
 // initialization step. Calling this function during the game will result in
 // unpredictable behaviour since it will update the AI state.
 ///////////////////////////////////////////////////////////////////////////////
 
 struct blob *p;
 static double stepID=0;
 static double oldX,oldY;
 double frame_inc=1.0/5.0;
 double dist;
 
 track_agents(ai,blobs);		// Call the tracking function to find each agent

 BT_drive(LEFT_MOTOR, RIGHT_MOTOR, 30);			// Start forward motion to establish heading
                                                // Will move for a few frames.
  
 if (ai->st.selfID==1&&ai->st.self!=NULL)
  fprintf(stderr,"Successfully identified self blob at (%f,%f)\n",ai->st.self->cx,ai->st.self->cy);
 if (ai->st.oppID==1&&ai->st.opp!=NULL)
  fprintf(stderr,"Successfully identified opponent blob at (%f,%f)\n",ai->st.opp->cx,ai->st.opp->cy);
 if (ai->st.ballID==1&&ai->st.ball!=NULL)
  fprintf(stderr,"Successfully identified ball blob at (%f,%f)\n",ai->st.ball->cx,ai->st.ball->cy);

 stepID+=frame_inc;
 if (stepID>=1&&ai->st.selfID==1)	// Stop after a suitable number of frames.
 {
  ai->st.state+=1;
  stepID=0;
  BT_all_stop(0);
 }
 else if (stepID>=1) stepID=0;

 // At each point, each agent currently in the field should have been identified.
 return;
}
/*********************************************************************************
 * End of blob ID and tracking code
 * ******************************************************************************/

/*********************************************************************************
 * Routine to initialize the AI 
 * *******************************************************************************/
int setupAI(int mode, int own_col, struct RoboAI *ai)
{
 /////////////////////////////////////////////////////////////////////////////
 // ** DO NOT CHANGE THIS FUNCTION **
 // This sets up the initial AI for the robot. There are three different modes:
 //
 // SOCCER -> Complete AI, tries to win a soccer game against an opponent
 // PENALTY -> Score a goal (no goalie!)
 // CHASE -> Kick the ball and chase it around the field
 //
 // Each mode sets a different initial state (0, 100, 200). Hence, 
 // AI states for SOCCER will be 0 through 99
 // AI states for PENALTY will be 100 through 199
 // AI states for CHASE will be 200 through 299
 //
 // You will of course have to add code to the AI_main() routine to handle
 // each mode's states and do the right thing.
 //
 // Your bot should not become confused about what mode it started in!
 //////////////////////////////////////////////////////////////////////////////        

 switch (mode) {
 case AI_SOCCER:
	fprintf(stderr,"Standard Robo-Soccer mode requested\n");
        ai->st.state=0;		// <-- Set AI initial state to 0
        break;
 case AI_PENALTY:
// 	fprintf(stderr,"Penalty mode! let's kick it!\n");
	ai->st.state=100;	// <-- Set AI initial state to 100
        break;
 case AI_CHASE:
	fprintf(stderr,"Chasing the ball...\n");
	ai->st.state=200;	// <-- Set AI initial state to 200
        break;	
 default:
	fprintf(stderr, "AI mode %d is not implemented, setting mode to SOCCER\n", mode);
	ai->st.state=0;
	}

 BT_all_stop(0);			// Stop bot,
 ai->runAI = AI_main;		// and initialize all remaining AI data
 ai->calibrate = AI_calibrate;
 ai->st.ball=NULL;
 ai->st.self=NULL;
 ai->st.opp=NULL;
 ai->st.side=0;
 ai->st.botCol=own_col;
 ai->st.old_bcx=0;
 ai->st.old_bcy=0;
 ai->st.old_scx=0;
 ai->st.old_scy=0;
 ai->st.old_ocx=0;
 ai->st.old_ocy=0;
 ai->st.bvx=0;
 ai->st.bvy=0;
 ai->st.svx=0;
 ai->st.svy=0;
 ai->st.ovx=0;
 ai->st.ovy=0;
 ai->st.sdx=0;
 ai->st.sdy=0;
 ai->st.odx=0;
 ai->st.ody=0;
 ai->st.bdx=0;
 ai->st.bdy=0;
 ai->st.selfID=0;
 ai->st.oppID=0;
 ai->st.ballID=0;
 ai->DPhead=NULL;
 fprintf(stderr,"Initialized!\n");

 return(1);
}

void AI_calibrate(struct RoboAI *ai, struct blob *blobs)
{
 // Basic colour blob tracking loop for calibration of vertical offset
 // See the handout for the sequence of steps needed to achieve calibration.
 // The code here just makes sure the image processing loop is constantly
 // tracking the bots while they're placed in the locations required
 // to do the calibration (i.e. you DON'T need to add anything more
 // in this function).
 track_agents(ai,blobs);
}


/**************************************************************************
 * AI state machine - this is where you will implement your soccer
 * playing logic
 * ************************************************************************/
void AI_main(struct RoboAI *ai, struct blob *blobs, void *state)
{
 /*************************************************************************
  This is your robot's state machine.
  
  It is called by the imageCapture code *once* per frame. And it *must not*
  enter a loop or wait for visual events, since no visual refresh will happen
  until this call returns!
  
  Therefore. Everything you do in here must be based on the states in your
  AI and the actions the robot will perform must be started or stopped 
  depending on *state transitions*. 

  E.g. If your robot is currently standing still, with state = 03, and
   your AI determines it should start moving forward and transition to
   state 4. Then what you must do is 
   - send a command to start forward motion at the desired speed
   - update the robot's state
   - return
  
  I can not emphasize this enough. Unless this call returns, no image
  processing will occur, no new information will be processed, and your
  bot will be stuck on its last action/state.

  You will be working with a state-based AI. You are free to determine
  how many states there will be, what each state will represent, and
  what actions the robot will perform based on the state as well as the
  state transitions.

  You must *FULLY* document your state representation in the report

  The first two states for each more are already defined:
  State 0,100,200 - Before robot ID has taken place (this state is the initial
            	    state, or is the result of pressing 'r' to reset the AI)
  State 1,101,201 - State after robot ID has taken place. At this point the AI
            	    knows where the robot is, as well as where the opponent and
            	    ball are (if visible on the playfield)

  Relevant UI keyboard commands:
  'r' - reset the AI. Will set AI state to zero and re-initialize the AI
	data structure.
  't' - Toggle the AI routine (i.e. start/stop calls to AI_main() ).
  'o' - Robot immediate all-stop! - do not allow your EV3 to get damaged!

   IMPORTANT NOTE: There are TWO sources of information about the 
                   location/parameters of each agent
                   1) The 'blob' data structures from the imageCapture module
                   2) The values in the 'ai' data structure.
                      The 'blob' data is incomplete and changes frame to frame
                      The 'ai' data should be more robust and stable
                      BUT in order for the 'ai' data to be updated, you
                      must call the function 'track_agents()' in your code
                      after eah frame!
                      
    DATA STRUCTURE ORGANIZATION:

    'RoboAI' data structure 'ai'
         \    \    \   \--- calibrate()  (pointer to AI_clibrate() )
          \    \    \--- runAI()  (pointer to the function AI_main() )
           \    \------ Display List head pointer 
            \_________ 'ai_data' data structure 'st'
                         \  \   \------- AI state variable and other flags
                          \  \---------- pointers to 3 'blob' data structures
                           \             (one per agent)
                            \------------ parameters for the 3 agents
                              
  ** Do not change the behaviour of the robot ID routine **
 **************************************************************************/

  static double ux,uy,len,mmx,mmy,tx,ty,x1,y1,x2,y2;
  double angDif;
  char line[1024];
  static int count=0;
  static double old_dx=0, old_dy=0;
      
  /************************************************************
   * Standard initialization routine for starter code,
   * from state **0 performs agent detection and initializes
   * directions, motion vectors, and locations
   * Triggered by toggling the AI on.
   * - Modified now (not in starter code!) to have local
   *   but STATIC data structures to keep track of robot
   *   parameters across frames (blob parameters change
   *   frame to frame, memoryless).
   ************************************************************/
 if (ai->st.state==0||ai->st.state==100||ai->st.state==200)  	// Initial set up - find own, ball, and opponent blobs
 {
  // Carry out self id process.
  fprintf(stderr,"Initial state, self-id in progress...\n");
  
  id_bot(ai,blobs);
  if ((ai->st.state%100)!=0)	  // The id_bot() routine will change the AI state to initial state + 1
  {				                 // if robot identification is successful.
      
   if (ai->st.self->cx>=512) ai->st.side=1; else ai->st.side=0;         // This sets the side the bot thinks as its own side 0->left, 1->right
   BT_all_stop(0);
   
   fprintf(stderr,"Self-ID complete. Current position: (%f,%f), current heading: [%f, %f], blob direction=[%f, %f], AI state=%d\n",ai->st.self->cx,ai->st.self->cy,ai->st.smx,ai->st.smy,ai->st.sdx,ai->st.sdy,ai->st.state);
   
   if (ai->st.self!=NULL)
   {
       // This checks that the motion vector and the blob direction vector
       // are pointing in the same direction. If they are not (the dot product
       // is less than 0) it inverts the blob direction vector so it points
       // in the same direction as the motion vector.
       if (((ai->st.smx*ai->st.sdx)+(ai->st.smy*ai->st.sdy))<0)
       {
           ai->st.self->dx*=-1.0;
           ai->st.self->dy*=-1.0;
           ai->st.sdx*=-1;
           ai->st.sdy*=-1;
       }
       old_dx=ai->st.sdx;
       old_dy=ai->st.sdy;
       heading_init(ai->st.sdx,ai->st.sdy);	// start heading tracker from the corrected direction
   }
  
   if (ai->st.opp!=NULL)
   {
       // Checks motion vector and blob direction for opponent. See above.
       if (((ai->st.omx*ai->st.odx)+(ai->st.omy*ai->st.ody))<0)
       {
           ai->st.opp->dx*=-1;
           ai->st.opp->dy*=-1;
           ai->st.odx*=-1;
           ai->st.ody*=-1;
       }       
   }

         
  }
  
  // Initialize BotInfo structures
   
 }
 else
 {
  /****************************************************************************
   TO DO:
   You will need to replace this 'catch-all' code with actual program logic to
   implement your bot's state-based AI.

   After id_bot() has successfully completed its work, the state should be
   1 - if the bot is in SOCCER mode
   101 - if the bot is in PENALTY mode
   201 - if the bot is in CHASE mode

   Your AI code needs to handle these states and their associated state
   transitions which will determine the robot's behaviour for each mode.

   Please note that in this function you should add appropriate functions below
   to handle each state's processing, and the code here should mostly deal with
   state transitions and with calling the appropriate function based on what
   the bot is supposed to be doing.
  *****************************************************************************/
//  fprintf(stderr,"Just trackin'!\n");	// bot, opponent, and ball.
 track_agents(ai,blobs);		// Currently, does nothing but endlessly track
 update_state(ai);
 }

 return;
}

/**********************************************************************************
 TO DO:

 Add the rest of your game playing logic below. Create appropriate functions to
 handle different states (be sure to name the states/functions in a meaningful
 way), and do any processing required in the space below.

 AI_main() should *NOT* do any heavy lifting. It should only call appropriate
 functions based on the current AI state.

 You will lose marks if AI_main() is cluttered with code that doesn't belong
 there.
**********************************************************************************/

/* Start of MOVEMENT CONSTANTS */
/***************************** */

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

// Penalty / kick parameters
#define PREKICK_ALIGNMENT_DISTANCE 200;	// distance behind the ball (pixels) where we line up
#define PREKICK_POSITION_TOLERANCE 25;	// how close to that spot counts as being there
#define PREKICK_ANGLE_TOLERANCE 8;	// degrees

// Movement constants (tuned in the lab)
#define TURN_SIGN -1		// flip this if the bot turns away from the target
#define DRIVE_POWER 30
#define SPIN_POWER_MAX 25
#define SPIN_POWER_MIN 10	// below this the motors stall
#define STEER_GAIN 25.0
#define ANGLE_TOL (6.0*M_PI/180.0)
#define TURN_FIRST_ANGLE (35.0*M_PI/180.0)	// if the target is more off than this, turn in place first
#define ARRIVE_TOL 18.0
#define SLOW_DIST 120.0
#define KICK_POWER 80
#define KICK_FRAMES 6

/*************************** */
/* End of MOVEMENT CONSTANTS */

static int cmd_dir=0;		// 1 = driving forward, -1 = backward, 0 = turning/stopped\

/*
 Heading tracking.
 sdx,sdy comes from the blob shape every frame, so it can point backwards.
 We keep the last heading and flip the new one if it disagrees. When we
 are driving we use the motion vector instead since that one is reliable.
*/
static double last_x=0, last_y=0;

/* Start of MOVEMENT FUNCTIONS */
/***************************** */

static char clamp_power(double p)
{
 if (p>100) p=100;
 if (p<-100) p=-100;
 return (char)p;
}

double dist(double x1, double y1, double x2, double y2)
{
 return sqrt((x2-x1)*(x2-x1)+(y2-y1)*(y2-y1));
}

// angle from vector a to vector b in radians (-pi..pi), positive is clockwise on screen
double signed_angle(double ax, double ay, double bx, double by)
{
 return atan2(ax*by-ay*bx,ax*bx+ay*by);
}

void heading_init(double x, double y)
{
 double m=sqrt(x*x+y*y);
 if (m<1e-6)
 {
  last_x=0;
  last_y=0;
  return;
 }
 last_x=x/m;
 last_y=y/m;
}

int get_heading(struct RoboAI *ai, double *hx, double *hy)
{
 double dx,dy,m,rx,ry;

 if (ai->st.self==NULL) return 0;
 dx=ai->st.sdx;
 dy=ai->st.sdy;
 m=sqrt(dx*dx+dy*dy);
 if (m<1e-6) return 0;
 dx/=m;
 dy/=m;

 if (last_x==0&&last_y==0)		// not set yet, use motion vector if there is one
 {
  if (ai->st.smx!=0||ai->st.smy!=0)
  {
   last_x=ai->st.smx;
   last_y=ai->st.smy;
  }
  else
  {
   last_x=dx;
   last_y=dy;
  }
 }

 if (cmd_dir!=0&&(ai->st.smx!=0||ai->st.smy!=0))
 {
  rx=cmd_dir*ai->st.smx;
  ry=cmd_dir*ai->st.smy;
 }
 else
 {
  rx=last_x;
  ry=last_y;
 }

 if (dx*rx+dy*ry<0)
 {
  dx=-dx;
  dy=-dy;
 }

 last_x=dx;
 last_y=dy;
 *hx=dx;
 *hy=dy;
 return 1;
}

int angle_to(struct RoboAI *ai, double tx, double ty, double *ang)
{
 double hx,hy;
 if (!get_heading(ai,&hx,&hy)) return 0;
 *ang=signed_angle(hx,hy,tx-ai->st.self->cx,ty-ai->st.self->cy);
 return 1;
}

/*
 Low level movement. These are called once per frame and return right
 away (AI_main can't block).
*/
void stop(struct RoboAI *ai)
{
 BT_all_stop(1);
 cmd_dir=0;
}

void move(struct RoboAI *ai, double power)
{
 BT_drive(LEFT_MOTOR,RIGHT_MOTOR,clamp_power(power));
 if (power>0) cmd_dir=1;
 else if (power<0) cmd_dir=-1;
 else cmd_dir=0;
}

// turn in place, angle is how much we still need to turn. returns 1 when close enough
int rotate(struct RoboAI *ai, double angle)
{
 double p;

 if (fabs(angle)<ANGLE_TOL)
 {
  stop(ai);
  return 1;
 }

 p=SPIN_POWER_MIN+(SPIN_POWER_MAX-SPIN_POWER_MIN)*fmin(fabs(angle)/M_PI,1.0);	// slow down near the target
 if (angle*TURN_SIGN>0)
  BT_turn(LEFT_MOTOR,clamp_power(p),RIGHT_MOTOR,clamp_power(-p));
 else
  BT_turn(LEFT_MOTOR,clamp_power(-p),RIGHT_MOTOR,clamp_power(p));
 cmd_dir=0;
 return 0;
}

// no kicker on the bot, so a kick is a short fast push forward. kick(ai,0) cancels it
int kick(struct RoboAI *ai, double power)
{
 static int frames=0;

 if (power==0)
 {
  stop(ai);
  frames=0;
  return 1;
 }

 if (frames<KICK_FRAMES)
 {
  move(ai,power);
  frames++;
  return 0;
 }
 stop(ai);
 frames=0;
 return 1;
}

/*
 Higher level movement
*/
int set_heading(struct RoboAI *ai, double dir_x, double dir_y)
{
 double hx,hy;

 if (!get_heading(ai,&hx,&hy))
 {
  stop(ai);
  return 0;
 }
 return rotate(ai,signed_angle(hx,hy,dir_x,dir_y));
}

// drive to (target_x,target_y). returns 1 when we get there
int move_to(struct RoboAI *ai, double target_x, double target_y)
{
 double ang,d,base,corr,hx,hy;

 if (ai->st.self==NULL)
 {
  stop(ai);
  return 0;
 }

 ai->DPhead=addCross(ai->DPhead,(int)target_x,(int)target_y,10,255,0,0);		// target (red)
 if (get_heading(ai,&hx,&hy))
  ai->DPhead=addVector(ai->DPhead,(int)ai->st.self->cx,(int)ai->st.self->cy,hx,hy,80,0,255,0);	// heading (green)

 d=dist(ai->st.self->cx,ai->st.self->cy,target_x,target_y);
 if (d<ARRIVE_TOL)
 {
  stop(ai);
  return 1;
 }

 if (!angle_to(ai,target_x,target_y,&ang))
 {
  stop(ai);
  return 0;
 }

 if (fabs(ang)>TURN_FIRST_ANGLE)
 {
  rotate(ai,ang);
  return 0;
 }

 if (d<SLOW_DIST) base=DRIVE_POWER/2.0;
 else base=DRIVE_POWER;
 corr=STEER_GAIN*ang*TURN_SIGN;
 if (corr>base) corr=base;
 if (corr<-base) corr=-base;
 BT_turn(LEFT_MOTOR,clamp_power(base+corr),RIGHT_MOTOR,clamp_power(base-corr));
 cmd_dir=1;
 return 0;
}

/***************************** */
/* End of MOVEMENT FUNCTIONS   */
/***************************** */
/* Start of GAMEPLAY CONSTANTS */
/***************************** */

/*
 Field / ball geometry
*/
#define FIELD_W 1024.0
#define FIELD_H 768.0
#define FIELD_MARGIN 70.0	// keep the bot centre this far from the walls
#define GOAL_LINE_MARGIN 40.0
#define BALL_REACH 100.0	// distance from bot centre to ball when the ball is in the tongs
#define WALL_STOP 20.0
#define CLEAR_R 90.0		// how far to stay from the ball when going around it
#define MIN_OFFSET (BALL_REACH+20.0)
#define CREEP_POWER 15
#define LOOKAHEAD 60.0
#define PUSH_FRAMES 10

#define POSSESSION_TOLERANCE -1
#define EDGE_TOLERANCE -1
#define CENTER_RANGE -1
#define DEFENSE_ALIGN_TOLERANCE -1

/*************************** */
/* End of GAMEPLAY CONSTANTS */

static void clamp_to_field(double *x, double *y)
{
 if (*x<FIELD_MARGIN) *x=FIELD_MARGIN;
 if (*x>FIELD_W-FIELD_MARGIN) *x=FIELD_W-FIELD_MARGIN;
 if (*y<FIELD_MARGIN) *y=FIELD_MARGIN;
 if (*y>FIELD_H-FIELD_MARGIN) *y=FIELD_H-FIELD_MARGIN;
}

// goal we are shooting at (side 0 = our side is the left, so shoot right)
void goal_position(struct RoboAI *ai, double *gx, double *gy)
{
 if (ai->st.side==0) *gx=FIELD_W;
 else *gx=0.0;
 *gy=FIELD_H/2.0;
}

// unit vector from the goal to the ball, i.e. the direction "behind" the ball
static int behind_dir(struct RoboAI *ai, double *ux, double *uy)
{
 double gx,gy,m;

 if (ai->st.ball==NULL) return 0;
 goal_position(ai,&gx,&gy);
 *ux=ai->st.ball->cx-gx;
 *uy=ai->st.ball->cy-gy;
 m=sqrt((*ux)*(*ux)+(*uy)*(*uy));
 if (m<1e-6) return 0;
 *ux/=m;
 *uy/=m;
 return 1;
}

// spot behind the ball to line up the kick from. moves closer to the ball if it would be outside the field
int prekick_point(struct RoboAI *ai, double *px, double *py)
{
 double ux,uy,off;

 if (!behind_dir(ai,&ux,&uy)) return 0;
 off=prekick_alignment_offset;
 while (off>MIN_OFFSET)
 {
  *px=ai->st.ball->cx+off*ux;
  *py=ai->st.ball->cy+off*uy;
  if (*px>=FIELD_MARGIN&&*px<=FIELD_W-FIELD_MARGIN&&*py>=FIELD_MARGIN&&*py<=FIELD_H-FIELD_MARGIN) return 1;
  off-=10.0;
 }
 *px=ai->st.ball->cx+MIN_OFFSET*ux;		// ball is right against a wall
 *py=ai->st.ball->cy+MIN_OFFSET*uy;
 clamp_to_field(px,py);
 return 1;
}

static double dist_to_segment(double bx, double by, double x1, double y1, double x2, double y2)
{
 double vx,vy,t,L2;

 vx=x2-x1;
 vy=y2-y1;
 L2=vx*vx+vy*vy;
 if (L2<1e-6) return dist(bx,by,x1,y1);
 t=((bx-x1)*vx+(by-y1)*vy)/L2;
 if (t<0) t=0;
 if (t>1) t=1;
 return dist(bx,by,x1+t*vx,y1+t*vy);
}

/*
 Picks where to drive to get behind the ball. If the straight line to the
 kick spot goes through the ball we go to a point beside the ball first.
 returns 1 = going to the spot, 2 = going around the ball, 0 = can't see
*/
int approach_target(struct RoboAI *ai, double *tx, double *ty)
{
 double px,py,ux,uy,nx,ny,side,wx,wy,clear;
 double bx,by,sx,sy;

 if (ai->st.self==NULL||!prekick_point(ai,&px,&py)||!behind_dir(ai,&ux,&uy)) return 0;
 bx=ai->st.ball->cx;
 by=ai->st.ball->cy;
 sx=ai->st.self->cx;
 sy=ai->st.self->cy;

 clear=CLEAR_R;
 if (clear>0.8*dist(bx,by,px,py)) clear=0.8*dist(bx,by,px,py);	// spot can be close to the ball near walls

 if (dist_to_segment(bx,by,sx,sy,px,py)>=clear)
 {
  *tx=px;
  *ty=py;
  return 1;
 }

 // go around on whichever side we're already on
 nx=-uy;
 ny=ux;
 if ((sx-bx)*nx+(sy-by)*ny>=0) side=1.0;
 else side=-1.0;
 wx=bx+side*1.5*CLEAR_R*nx+0.2*CLEAR_R*ux;
 wy=by+side*1.5*CLEAR_R*ny+0.2*CLEAR_R*uy;
 if (wx<FIELD_MARGIN||wx>FIELD_W-FIELD_MARGIN||wy<FIELD_MARGIN||wy>FIELD_H-FIELD_MARGIN)
 {
  side=-side;		// wall on that side, use the other one
  wx=bx+side*1.5*CLEAR_R*nx+0.2*CLEAR_R*ux;
  wy=by+side*1.5*CLEAR_R*ny+0.2*CLEAR_R*uy;
 }
 clamp_to_field(&wx,&wy);

 if (dist_to_segment(bx,by,sx,sy,wx,wy)<0.8*CLEAR_R)
 {
  // we're right in front of the ball, move sideways first
  wx=sx+side*1.5*CLEAR_R*nx;
  wy=sy+side*1.5*CLEAR_R*ny;
  clamp_to_field(&wx,&wy);
 }
 *tx=wx;
 *ty=wy;
 return 2;
}

int in_prekick_position(struct RoboAI *ai)
{
 double px,py;

 if (ai->st.self==NULL||!prekick_point(ai,&px,&py)) return 0;
 return dist(ai->st.self->cx,ai->st.self->cy,px,py)<prekick_position_tolerance;
}

int is_goal(struct RoboAI *ai)
{
 if (ai->st.ball==NULL) return 0;
 if (ai->st.side==0) return ai->st.ball->cx>FIELD_W-GOAL_LINE_MARGIN;
 return ai->st.ball->cx<GOAL_LINE_MARGIN;
}

/*
 Get behind the ball and kick it at the goal. Used by penalty (base=100)
 and chase (base=200).
  base+1 : drive to the spot behind the ball
  base+2 : turn to face the goal
  base+3 : creep up to the ball
  base+4 : kick
 returns 1 when the kick is done
*/
int approach_and_kick(struct RoboAI *ai, int base)
{
 static double best_bd=1e9;	// closest we got to the ball while creeping
 static int stuck=0;		// frames without getting closer
 int step,how;
 double tx,ty,gx,gy,hx,hy,ang,err,corr,bd,lx,ly,m,along,ax,ay;

 step=ai->st.state-base;

 if (step==4)
 {
  if (ai->st.self!=NULL&&get_heading(ai,&hx,&hy))
  {
   ax=ai->st.self->cx+hx*BALL_REACH;
   ay=ai->st.self->cy+hy*BALL_REACH;
   if (ax<WALL_STOP||ax>FIELD_W-WALL_STOP||ay<WALL_STOP||ay>FIELD_H-WALL_STOP)
   {
    kick(ai,0);		// too close to the wall, stop the kick
    fprintf(stderr,"kick stopped (wall)\n");
    return 1;
   }
  }
  if (kick(ai,KICK_POWER))
  {
   fprintf(stderr,"kick done, state=%d\n",ai->st.state);
   return 1;
  }
  return 0;
 }

 how=approach_target(ai,&tx,&ty);
 if (how==0||ai->st.ball==NULL)
 {
  stop(ai);		// lost the ball or the bot
  return 0;
 }
 goal_position(ai,&gx,&gy);
 bd=dist(ai->st.self->cx,ai->st.self->cy,ai->st.ball->cx,ai->st.ball->cy);

 ai->DPhead=addLine(ai->DPhead,(int)ai->st.ball->cx,(int)ai->st.ball->cy,(int)gx,(int)gy,0,255,255);	// ball to goal (cyan)
 fprintf(stderr,"state=%d target=%d to_target=%.0f ball_dist=%.0f\n",ai->st.state,how,dist(ai->st.self->cx,ai->st.self->cy,tx,ty),bd);

 if (step==1)
 {
  if (in_prekick_position(ai))
  {
   stop(ai);
   ai->st.state=base+2;
  }
  else move_to(ai,tx,ty);
 }
 else if (step==2)
 {
  if (!in_prekick_position(ai)&&dist(ai->st.self->cx,ai->st.self->cy,tx,ty)>2.0*prekick_position_tolerance)
   ai->st.state=base+1;		// ball moved or we got pushed
  else if (set_heading(ai,gx-ai->st.ball->cx,gy-ai->st.ball->cy))
  {
   best_bd=1e9;
   stuck=0;
   ai->st.state=base+3;
  }
 }
 else if (step==3)
 {
  // direction from ball to goal
  lx=gx-ai->st.ball->cx;
  ly=gy-ai->st.ball->cy;
  m=sqrt(lx*lx+ly*ly);
  lx/=m;
  ly/=m;
  along=(ai->st.self->cx-ai->st.ball->cx)*lx+(ai->st.self->cy-ai->st.ball->cy)*ly;	// < 0 means we're behind the ball

  if (!get_heading(ai,&hx,&hy))
  {
   stop(ai);
   return 0;
  }
  err=signed_angle(hx,hy,lx,ly);

  if (along>-0.5*BALL_REACH||bd>prekick_alignment_offset+2.0*prekick_position_tolerance)
  {
   stop(ai);		// not behind the ball anymore, start again
   ai->st.state=base+1;
   return 0;
  }
  if (fabs(err)>3.0*prekick_angle_tolerance*M_PI/180.0)
  {
   stop(ai);		// too far off, turn again
   ai->st.state=base+2;
   return 0;
  }

  if (bd<best_bd-3.0)
  {
   best_bd=bd;
   stuck=0;
  }
  else stuck++;		// not getting closer, probably pushing the ball

  if (bd<BALL_REACH||stuck>=PUSH_FRAMES)
  {
   stop(ai);
   ai->st.state=base+4;
   return 0;
  }

  // steer towards a point on the ball-goal line a bit ahead of us
  ax=ai->st.ball->cx+(along+LOOKAHEAD)*lx;
  ay=ai->st.ball->cy+(along+LOOKAHEAD)*ly;
  if (!angle_to(ai,ax,ay,&ang))
  {
   stop(ai);
   return 0;
  }
  corr=STEER_GAIN*ang*TURN_SIGN;
  if (corr>CREEP_POWER) corr=CREEP_POWER;
  if (corr<-CREEP_POWER) corr=-CREEP_POWER;
  BT_turn(LEFT_MOTOR,clamp_power(CREEP_POWER+corr),RIGHT_MOTOR,clamp_power(CREEP_POWER-corr));
  cmd_dir=1;
 }
 return 0;
}

/*********************
 STATE CHECK FUNCTIONS
 *********************/

int check_possession(struct RoboAI *ai) {
  if (ai->st.ball == NULL || ai->st.self == NULL || ai->st.opp == NULL) return -1;
  double d_self_to_ball = dist(ai->st.self->cx,ai->st.self->cy,ai->st.ball->cx,ai->st.ball->cy);
  double d_opp_to_ball = dist(ai->st.opp->cx,ai->st.opp->cy,ai->st.ball->cx,ai->st.ball->cy);

  if (d_self_to_ball < POSSESSION_TOLERANCE) // maybe add case where everyones ontop of each other (force a reset)
    return 1;
  if (d_opp_to_ball < POSSESSION_TOLERANCE)
    return 2;

  return 0;

}

int is_ball_near_edge(struct RoboAI *ai) {
  if (ai->st.ball == NULL) {
    return -1;
  }

  double d1 = fabs(ai->st.ball->cx, FIELD_WIDTH);
  double d2 = ai->st.ball->cx;
  double d3 = fabs(ai->st.ball->cy, FIELD_HEIGHT);
  double d4 = ai->st.ball->cy;

  return (fmin(d1, fmin(d2, fmin(d3, d4))) < EDGE_TOLERANCE);
}

int opponent_position(struct RoboAI *ai) {
  if (ai->st.opp == NULL) return -1;

  if (ai->st.opp->cy + CENTER_RANGE < FIELD_H/2.0)
    return 2;
  if (ai->st.opp->cy > FIELD_H/2.0 + CENTER_RANGE)
    return 1;
  return 0;
}

int ball_position(struct RoboAI *ai) {
  if (ai->st.ball == NULL) return -1;

  if (ai->st.ball->cy + CENTER_RANGE < FIELD_H/2.0)
    return 2;
  if (ai->st.ball->cy > FIELD_H/2.0 + CENTER_RANGE)
    return 1;
  return 0;
}

int in_defense_position(struct RobotAI *ai) {
  // get straight line from ball or opp to goal,
  if (ai->st.ball == NULL && ai->st.opp == NULL) return -1;
  struct blob *ref = (ai->st.ball == NULL) ? ai->st.opp : ai->st.ball;
  double gx, gy;
  goal_position(ai, &gx, &gy);

  double sgx, sgy;
  double ogx, ogy;

  sgx = ai->st.self->cx - gx;
  sgy = ai->st.self->cy - gy;
  ogx = ai->st.ref->cx - gx;
  ogy = ai->st.ref->cy - gy;

  double norm_sg = sqrt(sgx*sgx + sgy*sgy);
  double norm_og = sqrt(ogx*ogx + ogy*ogy);

  sgy /= norm_sg; sgx /= norm_sg;
  ogx /= norm_og; ogy /= norm_og;

  double theta = sgx*ogx + sgy*ogy;
  return theta < DEFENSE_ALIGN_TOLERANCE;
}

// chase: 201-204, go back to 201 after every kick
void chase_test(struct RoboAI *ai)
{
 if (approach_and_kick(ai,200)) ai->st.state=201;
}

// penalty: 101-104, then 105 = done
void update_state_penalty(struct RoboAI *ai)
{
 if (ai->st.state==105) return;
 if (approach_and_kick(ai,100)) ai->st.state=105;
}

void update_state_soccer(struct RoboAI *ai) {
 int in_prekick_position_b = in_prekick_position(ai);
 int is_goal_b = is_goal(ai);
 int possession_b = ((int x = check_possession(ai)) == -1) ? possession_b : x; // keep last known possession
 int is_ball_near_edge_b = is_ball_near_edge(ai);
 int opponent_position_b = opponent_position(ai); // 1 if left of goal, 0 if center, 2 if right of goal
 int ball_position_b == ball_position(ai);
 int in_defense_position_b = in_defense_position(ai);

 if (is_ball_near_edge_b == -1 || opponent_position_b == -1 || ball_position_b == -1 || in_defense_position_b == -1) {
  ai->st.state = 1; // reset
  return;
 }

 reevaluate:
 switch (ai->st.state) {
  case 1: // initial state
   if (possession_b == 2) {
    ai->st.state = 2; // initial state -> defense
   } else {
    ai->st.state = 50; // initial state -> score attempt
   }
   goto reevaluate;

  case 2: // defense
   if (in_defense_position_b && possession_b = 2) {
    // creep closer to opponent
    ai->st.state = 2; // defense <->
   } else if (possession_b = 2) {
    // move to defense position
    ai->st.state = 2; // defense <->
   } else {
    ai->st.state = 50; // defense -> score attempt
    goto reevaluate;
   }
   break;

  case 50: // score attempt
   if (possession_b == 0) { // neither
    // get possession
    ai->st.state = 50; // attempt <->
   } else if (possession_b == 1) { // self
    if (is_ball_near_edge_b) {
     ai->st.state = 51; // score attempt -> score edge
    } else if (opponent_position_b == ball_position_b) {
     ai->st.state = 53; // score attempt -> score cross
    } else if (opponent_position_b == 0) {
     ai->st.state = 53; // score attempt -> score cross
    } else {
     ai->st.state = 52; // score attempt -> score center
    }
    goto reevaluate;
   } else { // opp
    ai->st.state = 2; // score attempt -> defense
    goto reevaluate;
   }
   break;

  case 51: // score edge
   if (possession_b == 0) {
    ai->st.state = 50; // score edge -> score attempt
    goto reevaluate;
   } else if (possession_b == 1) {
    // attempt to score
    ai->st.state = 1; // score edge -> initial state  (CHANGE MAYBE)
   } else {
    ai->st.state = 2 // score edge -> defense
    goto reevaluate;
   }
   break;

  case 52: // score center
   if (possession_b == 0) {
    ai->st.state = 50; // score edge -> score attempt
    goto reevaluate;
   } else if (possession_b == 1) {
    // attempt to score
    ai->st.state = 1; // score edge -> initial state  (CHANGE MAYBE)
   } else {
    ai->st.state = 2 // score edge -> defense
    goto reevaluate;
   }
   break;

  case 53: // score cross
   if (possession_b == 0) {
    ai->st.state = 50; // score edge -> score attempt
    goto reevaluate;
   } else if (possession_b == 1) {
    // attempt to scored
    ai->st.state = 1; // score edge -> initial state  (CHANGE MAYBE)
   } else {
    ai->st.state = 2 // score edge -> defense
    goto reevaluate;
   }

  default:
   at->st.state = 1; // return to initial state
   goto reevaluate;
 }

 return;
}

void update_state(struct RoboAI *ai)
{
 int state=ai->st.state;

 ai->DPhead=clearDP(ai->DPhead);

 if (state<100) update_state_soccer(ai);		// TODO soccer mode
 else if (state<200) update_state_penalty(ai);
 else if (state<300) chase_test(ai);
}
