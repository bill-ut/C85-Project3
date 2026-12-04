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
      
   if (ai->st.self->cx>=sx/2) ai->st.side=1; else ai->st.side=0;         // This sets the side the bot thinks as its own side 0->left, 1->right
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
       kicker_init();				// remember where the kicker is resting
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

#include <time.h>

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

#define DEG (M_PI/180.0)

// Penalty / kick parameters
double prekick_alignment_offset=200;	// distance behind the ball (pixels) where we line up
double prekick_position_tolerance=25;	// how close to that spot counts as being there
double prekick_angle_tolerance=8;	// degrees

// Movement (tuned in the lab)
#define TURN_SIGN -1		// flip this if the bot turns away from the target
#define DRIVE_POWER 100		// full speed, getting to the ball first matters
#define MIN_DRIVE_POWER 25	// slowest we go when we're almost at the target
#define SLOW_DIST 250.0		// start slowing down this far from the target
#define SPIN_POWER_MAX 38
#define SPIN_FULL_ANGLE (120.0*DEG)	// turn at full spin power when this far off or more
#define SPIN_POWER_MIN 10	// below this the motors stall
#define ANGLE_TOL (6.0*DEG)
#define TURN_FIRST_ANGLE (35.0*DEG)	// if the target is more off than this, turn in place first
#define ARRIVE_TOL 18.0

// Steering PID on the heading error
#define STEER_KP 25.0		// turns toward the target
#define STEER_KI 15.0		// cancels a steady drift (one motor stronger)
#define STEER_KD 1.0		// damps wobble
#define STEER_I_MAX 0.6

// Kicker (motor on port C). Starts at rest, kicks by turning counter clockwise.
#define KICKER_PORT MOTOR_C
#define KICKER_PORT_NO 2	// port number for reading the motor count (A=0 B=1 C=2 D=3)
#define KICKER_DIR -1		// -1 = counter clockwise, flip to 1 if it swings the wrong way
#define KICKER_DEG 60		// how far it swings, keep it under the physical limit
#define KICK_POWER 100
#define KICKER_RETURN_POWER 30
#define KICK_OUT_MS 300		// time for the swing before bringing it back
#define KICK_BACK_MS 500	// time for it to get back to rest

// Field
// the field is the whole camera image (1280x720 in the lab). sx,sy come from imageCapture
static double field_w(void) { return (double)sx; }
static double field_h(void) { return (double)sy; }
#define FIELD_W field_w()
#define FIELD_H field_h()
#define FIELD_MARGIN 70.0	// keep the bot centre this far from the walls
#define GOAL_LINE_MARGIN 40.0

// Approach and kick
#define BALL_REACH 100.0	// bot centre to ball when the ball is in the tongs
#define CLEAR_R 90.0		// how far to stay from the ball when going around it
#define MIN_OFFSET (BALL_REACH+20.0)
#define CREEP_POWER 15		// keep this low near the ball, faster misses it near walls
#define CREEP_FAST 40		// creep speed while the ball is still far
#define CREEP_SLOW_DIST 50.0	// go down to CREEP_POWER this far before the ball is in the tongs
#define LOOKAHEAD 60.0
#define KICK_ANGLE_TOL 8.0	// degrees, keep it above ANGLE_TOL
#define PUSH_FRAMES 10
#define AIM_TRIM_DEG 0.0	// fixes a consistent miss: + turns every shot clockwise on screen

// Soccer
#define POSSESSION_TOLERANCE 150.0	// this close to the ball counts as us having it
#define OPP_POSSESSION_TOLERANCE 110.0	// the opponent only has it when the ball is this close to them (about at their front)
#define EDGE_TOLERANCE 120.0		// ball this close to a wall counts as near the edge
#define CENTER_RANGE 80.0		// within this of the middle (up/down) counts as centre
#define DEFENSE_ALIGN_TOLERANCE 0.97	// cos of the angle, about 14 degrees
#define DEFENSE_DIST 220.0		// where we wait in front of our goal
#define GOAL_AREA 110.0			// never go closer than this to our own goal line
#define OPP_GAP 180.0			// when creeping in on defense, stay this far from the ball
#define OPP_CLEAR 120.0			// opponent this close and in front of us = back off
#define AVOID_R 170.0			// keep our path this far from the opponent
#define REVERSE_POWER 20
#define GOAL_AIM_OFFSET 60.0		// aim this far above/below the goal centre

// Dribbling (soccer only, penalty can't carry the ball)
#define DRIBBLE_POWER 40		// speed while carrying the ball, too fast and it rolls out of the tongs
#define TONGS_DIST (BALL_REACH+30.0)	// ball this close and in front of us = it's in the tongs
#define TONGS_ANGLE (30.0*DEG)
#define DRIBBLE_START_ANGLE (90.0*DEG)	// only start carrying if we're facing the goal side
#define SHOOT_DIST 300.0		// carry the ball until it's this close to the goal, then shoot
#define DRIBBLE_MAX 150		// frames (about 5 s), don't hog the ball

static int cmd_dir=0;		// 1 = driving forward, -1 = backward, 0 = turning/stopped
static double aim_offset_y=0;	// only soccer changes this

/*
 Small helpers
*/
static double clamp(double v, double lo, double hi)
{
 if (v<lo) return lo;
 if (v>hi) return hi;
 return v;
}

static char clamp_power(double p)
{
 return (char)clamp(p,-100,100);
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

// makes (x,y) length 1. returns 0 if it's too short
static int unit(double *x, double *y)
{
 double m=sqrt((*x)*(*x)+(*y)*(*y));
 if (m<1e-6) return 0;
 *x/=m;
 *y/=m;
 return 1;
}

static int in_field(double x, double y)
{
 return x>=FIELD_MARGIN&&x<=FIELD_W-FIELD_MARGIN&&y>=FIELD_MARGIN&&y<=FIELD_H-FIELD_MARGIN;
}

static void clamp_to_field(double *x, double *y)
{
 *x=clamp(*x,FIELD_MARGIN,FIELD_W-FIELD_MARGIN);
 *y=clamp(*y,FIELD_MARGIN,FIELD_H-FIELD_MARGIN);
}

static double dist_to_segment(double px, double py, double x1, double y1, double x2, double y2)
{
 double vx=x2-x1, vy=y2-y1, L2=vx*vx+vy*vy, t;

 if (L2<1e-6) return dist(px,py,x1,y1);
 t=clamp(((px-x1)*vx+(py-y1)*vy)/L2,0,1);
 return dist(px,py,x1+t*vx,y1+t*vy);
}

static double now_ms(void)
{
 struct timespec t;
 clock_gettime(CLOCK_MONOTONIC,&t);
 return t.tv_sec*1000.0+t.tv_nsec/1000000.0;
}

/*
 Heading tracking.
 sdx,sdy comes from the blob shape every frame, so it can point backwards.
 We keep the last heading and flip the new one if it disagrees. When we
 are driving we use the motion vector instead since that one is reliable.
*/
static double last_x=0, last_y=0;

void heading_init(double x, double y)
{
 if (!unit(&x,&y)) x=y=0;
 last_x=x;
 last_y=y;
}

int get_heading(struct RoboAI *ai, double *hx, double *hy)
{
 double dx=ai->st.sdx, dy=ai->st.sdy, rx, ry;
 int moving=(ai->st.smx!=0||ai->st.smy!=0);

 if (ai->st.self==NULL||!unit(&dx,&dy)) return 0;

 if (last_x==0&&last_y==0)		// not set yet, use the motion vector if there is one
 {
  last_x=moving?ai->st.smx:dx;
  last_y=moving?ai->st.smy:dy;
 }

 if (cmd_dir!=0&&moving)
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
 *hx=last_x=dx;
 *hy=last_y=dy;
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
 Steering PID. P turns toward the target, I cancels a steady drift,
 D damps wobble. Returns the left/right power difference.
*/
static int pid_on=0;		// 1 while we're driving and steering
static double pid_i=0, pid_prev=0, pid_time=0;

static double steer_pid(double ang)
{
 double now=now_ms(), dt=0, d=0;

 if (!pid_on||now-pid_time>300)	// just started driving (or paused): start fresh
 {
  pid_i=0;
  pid_prev=ang;
 }
 else dt=(now-pid_time)/1000.0;

 pid_i=clamp(pid_i+ang*dt,-STEER_I_MAX,STEER_I_MAX);
 if (dt>0) d=(ang-pid_prev)/dt;
 pid_prev=ang;
 pid_time=now;
 pid_on=1;
 return STEER_KP*ang+STEER_KI*pid_i+STEER_KD*d;
}

/*
 Low level movement. These are called once per frame and return right
 away (AI_main can't block).
*/
void stop(struct RoboAI *ai)
{
 BT_motor_port_stop(LEFT_MOTOR|RIGHT_MOTOR,1);	// only the wheels, leave the kicker alone
 cmd_dir=0;
 pid_on=0;
}

void move(struct RoboAI *ai, double power)
{
 BT_drive(LEFT_MOTOR,RIGHT_MOTOR,clamp_power(power));
 cmd_dir=(power>0)-(power<0);
}

// drive forward at 'base' power, steering by the heading error 'ang'
static void drive_steer(double base, double ang)
{
 double corr=clamp(steer_pid(ang)*TURN_SIGN,-base,base);
 BT_turn(LEFT_MOTOR,clamp_power(base+corr),RIGHT_MOTOR,clamp_power(base-corr));
 cmd_dir=1;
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
 p=SPIN_POWER_MIN+(SPIN_POWER_MAX-SPIN_POWER_MIN)*fmin(fabs(angle)/SPIN_FULL_ANGLE,1.0);	// slow down near the target
 if (angle*TURN_SIGN<0) p=-p;
 BT_turn(LEFT_MOTOR,clamp_power(p),RIGHT_MOTOR,clamp_power(-p));
 cmd_dir=0;
 pid_on=0;
 return 0;
}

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

// drive to (tx,ty). returns 1 when we get there
int move_to(struct RoboAI *ai, double tx, double ty)
{
 double ang,d,hx,hy;

 if (ai->st.self==NULL)
 {
  stop(ai);
  return 0;
 }

 ai->DPhead=addCross(ai->DPhead,(int)tx,(int)ty,10,255,0,0);		// target (red)
 if (get_heading(ai,&hx,&hy))
  ai->DPhead=addVector(ai->DPhead,(int)ai->st.self->cx,(int)ai->st.self->cy,hx,hy,80,0,255,0);	// heading (green)

 d=dist(ai->st.self->cx,ai->st.self->cy,tx,ty);
 if (d<ARRIVE_TOL)
 {
  stop(ai);
  return 1;
 }
 if (!angle_to(ai,tx,ty,&ang))
 {
  stop(ai);
  return 0;
 }
 if (fabs(ang)>TURN_FIRST_ANGLE) rotate(ai,ang);
 else drive_steer(fmax(MIN_DRIVE_POWER,DRIVE_POWER*fmin(d/SLOW_DIST,1.0)),ang);	// full speed, slowing down near the target
 return 0;
}

/*
 Kicker.
 The API can only run motors for a time, so we send the EV3 commands
 directly: one turns a motor a set number of degrees and then holds it, the
 other reads the motor's rotation count. Same message format as btcomm.c.
*/
extern int *socket_id;
extern int message_id_counter;

static int kicker_rest=0;	// motor count at the rest position
static int kicker_ready=0;	// 1 once we've read the rest position

// send a direct command and wait for the reply. returns 0 if it worked
static int ev3_send(unsigned char *cmd, int len, unsigned char *reply)
{
 memset(reply,0,1024);
 cmd[2]=message_id_counter&0xFF;
 cmd[3]=(message_id_counter>>8)&0xFF;
 write(*socket_id,cmd,len);
 while (read(*socket_id,reply,1023)==0);
 message_id_counter++;
 return reply[4]==0x02?0:-1;
}

// turn a motor 'degrees' at 'power' (sign = direction), then brake and hold
static int motor_step(char port_id, char power, int degrees)
{
 unsigned char reply[1024];
 unsigned char cmd[22]={LC0(20),0x00, 0x00,0x00, 0x00, 0x00,0x00, opOUTPUT_STEP_POWER, 0x00, 0x00, 0x81,0x00,
                        LC2_byte0(),0,0,			// ramp up (0 degrees)
                        LC2_byte0(),0,0,			// constant part, filled in below
                        LC2_byte0(),0,0,			// ramp down (0 degrees)
                        LC0(1)};				// brake at the end

 if (power>100||power<-100||degrees<=0) return -1;
 cmd[9]=port_id;
 cmd[11]=power;
 cmd[16]=LX_byte1(degrees);
 cmd[17]=LX_byte2(degrees);
 if (ev3_send(cmd,22,reply))
 {
  fprintf(stderr,"motor_step(): command failed\n");
  return -1;
 }
 return 0;
}

// read a motor's rotation count (degrees). port_no is 0-3 for A-D
static int motor_count(int port_no, int *count)
{
 unsigned char reply[1024];
 unsigned char cmd[11]={0x09,0x00, 0x00,0x00, 0x00, 0x04,0x00, opOUTPUT_GET_COUNT, LC0(0), LC0(port_no), 0x60};

 if (ev3_send(cmd,11,reply))
 {
  fprintf(stderr,"motor_count(): command failed\n");
  return -1;
 }
 *count=*((int *)&reply[5]);
 return 0;
}

// call once while the kicker is at rest (done after self-ID)
void kicker_init(void)
{
 if (kicker_ready) return;
 if (motor_count(KICKER_PORT_NO,&kicker_rest)==0)
 {
  kicker_ready=1;
  fprintf(stderr,"kicker rest position = %d\n",kicker_rest);
 }
}

// bring the kicker back to where it started
static void kicker_return(void)
{
 int now,diff;

 if (kicker_ready&&motor_count(KICKER_PORT_NO,&now)==0) diff=now-kicker_rest;
 else diff=KICKER_DIR*KICKER_DEG;		// couldn't read it, assume a full swing
 if (diff>2) motor_step(KICKER_PORT,-KICKER_RETURN_POWER,diff);
 else if (diff<-2) motor_step(KICKER_PORT,KICKER_RETURN_POWER,-diff);
}

// call every frame until it returns 1 (kicker back at rest). kick(ai,0) cancels
int kick(struct RoboAI *ai, double power)
{
 static int phase=0;		// 0 = at rest, 1 = swinging out, 2 = coming back
 static double t0=0;

 if (power==0)
 {
  if (phase!=0) kicker_return();
  phase=0;
  return 1;
 }

 if (phase==0)
 {
  stop(ai);			// don't drive while kicking
  kicker_init();
  motor_step(KICKER_PORT,clamp_power(KICKER_DIR*power),KICKER_DEG);
 }
 else if (phase==1)
 {
  if (now_ms()-t0<KICK_OUT_MS) return 0;
  kicker_return();
 }
 else
 {
  if (now_ms()-t0<KICK_BACK_MS) return 0;
  phase=0;
  return 1;
 }
 phase++;
 t0=now_ms();
 return 0;
}

/*
 Goals and the spot behind the ball
*/

// goal we are shooting at (side 0 = our side is the left, so shoot right)
void goal_position(struct RoboAI *ai, double *gx, double *gy)
{
 *gx=ai->st.side==0?FIELD_W:0.0;
 *gy=FIELD_H/2.0+aim_offset_y;
}

// goal we are defending
void own_goal_position(struct RoboAI *ai, double *gx, double *gy)
{
 *gx=ai->st.side==0?0.0:FIELD_W;
 *gy=FIELD_H/2.0;
}

// unit vector we want to kick the ball along (ball to goal, turned by AIM_TRIM_DEG)
static int shot_dir(struct RoboAI *ai, double *lx, double *ly)
{
 double gx,gy,x,y,a=AIM_TRIM_DEG*DEG;

 if (ai->st.ball==NULL) return 0;
 goal_position(ai,&gx,&gy);
 x=gx-ai->st.ball->cx;
 y=gy-ai->st.ball->cy;
 if (!unit(&x,&y)) return 0;
 *lx=x*cos(a)-y*sin(a);
 *ly=x*sin(a)+y*cos(a);
 return 1;
}

// spot behind the ball to line up the kick from. moves closer to the ball if it would be outside the field
int prekick_point(struct RoboAI *ai, double *px, double *py)
{
 double lx,ly,off;

 if (!shot_dir(ai,&lx,&ly)) return 0;
 for (off=prekick_alignment_offset;off>MIN_OFFSET;off-=10.0)
 {
  *px=ai->st.ball->cx-off*lx;
  *py=ai->st.ball->cy-off*ly;
  if (in_field(*px,*py)) return 1;
 }
 *px=ai->st.ball->cx-MIN_OFFSET*lx;		// ball is right against a wall
 *py=ai->st.ball->cy-MIN_OFFSET*ly;
 clamp_to_field(px,py);
 return 1;
}

/*
 Waypoint for going around something at (cx,cy).
 n is the sideways direction, side picks which way (switches if that's off the field),
 (fx,fy) is pushed onto the waypoint. If we're right behind the thing we step sideways first.
*/
static void go_around(struct RoboAI *ai, double cx, double cy, double nx, double ny, double side,
                      double off, double fx, double fy, double r, double *tx, double *ty)
{
 double sx=ai->st.self->cx, sy=ai->st.self->cy;

 *tx=cx+side*off*nx+fx;
 *ty=cy+side*off*ny+fy;
 if (!in_field(*tx,*ty))
 {
  side=-side;
  *tx=cx+side*off*nx+fx;
  *ty=cy+side*off*ny+fy;
 }
 clamp_to_field(tx,ty);

 if (dist_to_segment(cx,cy,sx,sy,*tx,*ty)<0.8*r)
 {
  *tx=sx+side*off*nx;
  *ty=sy+side*off*ny;
  clamp_to_field(tx,ty);
 }
}

// if the way to (tx,ty) goes near the opponent, go around it instead. returns 1 if the target changed
static int avoid_opponent(struct RoboAI *ai, double *tx, double *ty)
{
 double ox,oy,sx,sy,nx,ny;

 if (ai->st.opp==NULL||ai->st.self==NULL) return 0;
 ox=ai->st.opp->cx;
 oy=ai->st.opp->cy;
 sx=ai->st.self->cx;
 sy=ai->st.self->cy;
 if (dist_to_segment(ox,oy,sx,sy,*tx,*ty)>=AVOID_R) return 0;

 nx=-(*ty-sy);			// sideways to our path
 ny=*tx-sx;
 if (!unit(&nx,&ny)) return 0;
 go_around(ai,ox,oy,nx,ny,(ox-sx)*nx+(oy-sy)*ny>0?-1.0:1.0,1.4*AVOID_R,0,0,AVOID_R,tx,ty);	// away from the opponent
 return 1;
}

/*
 Picks where to drive to get behind the ball. If the straight line to the
 kick spot goes through the ball we go to a point beside the ball first.
 returns 1 = going to the spot, 2 = going around the ball, 3 = going around the opponent, 0 = can't see
*/
int approach_target(struct RoboAI *ai, double *tx, double *ty)
{
 double px,py,lx,ly,bx,by,sx,sy,clear;
 int how=1;

 if (ai->st.self==NULL||!prekick_point(ai,&px,&py)||!shot_dir(ai,&lx,&ly)) return 0;
 bx=ai->st.ball->cx;
 by=ai->st.ball->cy;
 sx=ai->st.self->cx;
 sy=ai->st.self->cy;

 clear=fmin(CLEAR_R,0.8*dist(bx,by,px,py));	// spot can be close to the ball near walls
 *tx=px;
 *ty=py;
 if (dist_to_segment(bx,by,sx,sy,px,py)<clear)
 {
  // ball is in the way, go around it on whichever side we're already on
  go_around(ai,bx,by,ly,-lx,(sx-bx)*ly-(sy-by)*lx>=0?1.0:-1.0,1.5*CLEAR_R,-0.2*CLEAR_R*lx,-0.2*CLEAR_R*ly,CLEAR_R,tx,ty);
  how=2;
 }
 if (avoid_opponent(ai,tx,ty)) return 3;
 return how;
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
 Get behind the ball and kick it at the goal. Used by penalty (base=100),
 chase (base=200) and soccer (base=60).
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
 int step=ai->st.state-base, how, wall;
 double tx,ty,hx,hy,ang,err,bd,lx,ly,along,sx,sy,bx,by,px,py;

 if (step==4)
 {
  if (!kick(ai,KICK_POWER)) return 0;
  fprintf(stderr,"kick done, state=%d\n",ai->st.state);
  return 1;
 }

 how=approach_target(ai,&tx,&ty);
 if (how==0||!shot_dir(ai,&lx,&ly))
 {
  stop(ai);		// lost the ball or the bot
  return 0;
 }
 sx=ai->st.self->cx;
 sy=ai->st.self->cy;
 bx=ai->st.ball->cx;
 by=ai->st.ball->cy;
 bd=dist(sx,sy,bx,by);

 // ball in a corner: there's no room behind it, so the kick spot ends up right beside the ball.
 // then just face the ball and kick it out instead of trying to line up with the goal
 wall=prekick_point(ai,&px,&py)&&dist(px,py,bx,by)<BALL_REACH&&bd>1.0;
 if (wall)
 {
  lx=(bx-sx)/bd;
  ly=(by-sy)/bd;
 }

 ai->DPhead=addLine(ai->DPhead,(int)bx,(int)by,(int)(bx+lx*600),(int)(by+ly*600),0,255,255);	// shot line (cyan)
 fprintf(stderr,"state=%d target=%d to_target=%.0f ball_dist=%.0f\n",ai->st.state,how,dist(sx,sy,tx,ty),bd);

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
  if (!in_prekick_position(ai)&&dist(sx,sy,tx,ty)>2.0*prekick_position_tolerance)
   ai->st.state=base+1;		// ball moved or we got pushed
  else if (set_heading(ai,lx,ly))
  {
   best_bd=1e9;
   stuck=0;
   ai->st.state=base+3;
  }
 }
 else if (step==3)
 {
  if (!get_heading(ai,&hx,&hy))
  {
   stop(ai);
   return 0;
  }
  along=(sx-bx)*lx+(sy-by)*ly;		// < 0 means we're behind the ball
  err=signed_angle(hx,hy,lx,ly);

  if ((!wall&&along>-0.5*BALL_REACH)||bd>prekick_alignment_offset+2.0*prekick_position_tolerance)
  {
   stop(ai);		// not behind the ball anymore, start again
   ai->st.state=base+1;
   return 0;
  }
  if (fabs(err)>3.0*prekick_angle_tolerance*DEG)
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
   if (fabs(err)>KICK_ANGLE_TOL*DEG) rotate(ai,err);	// ball is at the tongs but we're not lined up yet
   else
   {
    stop(ai);
    ai->st.state=base+4;
   }
   return 0;
  }

  // steer towards a point on the shot line a bit ahead of us
  if (!angle_to(ai,bx+(along+LOOKAHEAD)*lx,by+(along+LOOKAHEAD)*ly,&ang))
  {
   stop(ai);
   return 0;
  }
  if (bd>BALL_REACH+CREEP_SLOW_DIST) drive_steer(CREEP_FAST,ang);
  else drive_steer(CREEP_POWER,ang);
 }
 return 0;
}

/*********************
 STATE CHECK FUNCTIONS
 *********************/

// 1 if we have the ball, 2 if the opponent does, 0 if neither, -1 if we can't tell
int check_possession(struct RoboAI *ai)
{
 double d_self,d_opp=1e9;		// no opponent on the field = it's far away

 if (ai->st.ball==NULL||ai->st.self==NULL) return -1;
 d_self=dist(ai->st.self->cx,ai->st.self->cy,ai->st.ball->cx,ai->st.ball->cy);
 if (ai->st.opp!=NULL) d_opp=dist(ai->st.opp->cx,ai->st.opp->cy,ai->st.ball->cx,ai->st.ball->cy);

 if (d_self<POSSESSION_TOLERANCE&&d_self<=d_opp) return 1;
 if (d_opp<OPP_POSSESSION_TOLERANCE) return 2;
 return 0;
}

int is_ball_near_edge(struct RoboAI *ai)
{
 double x,y;

 if (ai->st.ball==NULL) return -1;
 x=ai->st.ball->cx;
 y=ai->st.ball->cy;
 return fmin(FIELD_W-x,fmin(x,fmin(FIELD_H-y,y)))<EDGE_TOLERANCE;
}

// 2 if above the middle (top of the screen), 1 if below, 0 if centre
static int which_half(double y)
{
 if (y+CENTER_RANGE<FIELD_H/2.0) return 2;
 if (y>FIELD_H/2.0+CENTER_RANGE) return 1;
 return 0;
}

// no opponent counts as centre
int opponent_position(struct RoboAI *ai)
{
 if (ai->st.opp==NULL) return 0;
 return which_half(ai->st.opp->cy);
}

int ball_position(struct RoboAI *ai)
{
 if (ai->st.ball==NULL) return -1;
 return which_half(ai->st.ball->cy);
}

// what we defend against: the ball, or the opponent if we can't see the ball
static struct blob *defense_ref(struct RoboAI *ai)
{
 if (ai->st.ball!=NULL) return ai->st.ball;
 return ai->st.opp;
}

// 1 iff we're on the line between the ball (or opponent) and our own goal
int in_defense_position(struct RoboAI *ai)
{
 struct blob *ref=defense_ref(ai);
 double gx,gy,sgx,sgy,rgx,rgy,ns,nr;

 if (ai->st.self==NULL||ref==NULL) return -1;
 own_goal_position(ai,&gx,&gy);
 sgx=ai->st.self->cx-gx;
 sgy=ai->st.self->cy-gy;
 rgx=ref->cx-gx;
 rgy=ref->cy-gy;
 ns=sqrt(sgx*sgx+sgy*sgy);
 nr=sqrt(rgx*rgx+rgy*rgy);
 if (ns<1e-6||nr<1e-6) return 0;
 if (ns>nr) return 0;			// we're further from our goal than the ball
 return (sgx*rgx+sgy*rgy)/(ns*nr)>DEFENSE_ALIGN_TOLERANCE;
}

// opponent close and in front of us
static int opp_blocking(struct RoboAI *ai)
{
 double ang;

 if (ai->st.opp==NULL||ai->st.self==NULL) return 0;
 if (dist(ai->st.self->cx,ai->st.self->cy,ai->st.opp->cx,ai->st.opp->cy)>OPP_CLEAR) return 0;
 if (!angle_to(ai,ai->st.opp->cx,ai->st.opp->cy,&ang)) return 0;
 return fabs(ang)<45.0*DEG;
}

/*********************
 SOCCER ACTIONS
 (one motor command per frame)
 *********************/

// keep a target off our own goal line
static void keep_off_goal(struct RoboAI *ai, double *tx, double *ty)
{
 if (ai->st.side==0&&*tx<GOAL_AREA) *tx=GOAL_AREA;
 if (ai->st.side==1&&*tx>FIELD_W-GOAL_AREA) *tx=FIELD_W-GOAL_AREA;
 clamp_to_field(tx,ty);
}

// spot on the line from our goal to the ball. creep=0 waits near the goal, creep=1 moves up towards the ball
static int defense_point(struct RoboAI *ai, int creep, double *tx, double *ty)
{
 struct blob *ref=defense_ref(ai);
 double gx,gy,ux,uy,m,d=DEFENSE_DIST;

 if (ref==NULL) return 0;
 own_goal_position(ai,&gx,&gy);
 ux=ref->cx-gx;
 uy=ref->cy-gy;
 m=sqrt(ux*ux+uy*uy);
 if (!unit(&ux,&uy)) return 0;

 if (creep&&m-OPP_GAP>d) d=m-OPP_GAP;
 *tx=gx+d*ux;
 *ty=gy+d*uy;
 keep_off_goal(ai,tx,ty);
 return 1;
}

// get to the defense spot, then face the ball
static void soccer_defend(struct RoboAI *ai, int creep)
{
 double tx,ty,gx,gy;

 if (ai->st.self==NULL)
 {
  stop(ai);
  return;
 }
 if (!creep&&ai->st.opp!=NULL)
 {
  // move to defense position: halfway between our goal and the opponent
  own_goal_position(ai,&gx,&gy);
  tx=(gx+ai->st.opp->cx)/2.0;
  ty=(gy+ai->st.opp->cy)/2.0;
  keep_off_goal(ai,&tx,&ty);
 }
 else if (!defense_point(ai,creep,&tx,&ty))
 {
  stop(ai);
  return;
 }
 avoid_opponent(ai,&tx,&ty);
 if (dist(ai->st.self->cx,ai->st.self->cy,tx,ty)>=ARRIVE_TOL) move_to(ai,tx,ty);
 else if (ai->st.ball!=NULL) set_heading(ai,ai->st.ball->cx-ai->st.self->cx,ai->st.ball->cy-ai->st.self->cy);
 else stop(ai);
}

// head for the spot behind the ball (going around it if needed)
static void soccer_get_ball(struct RoboAI *ai)
{
 double tx,ty;

 if (approach_target(ai,&tx,&ty)) move_to(ai,tx,ty);
 else stop(ai);
}

// opponent in the way: back up if there's room behind us (and it's not our goal), otherwise stop
static void back_off(struct RoboAI *ai)
{
 double hx,hy,rx,ry,gx,gy;

 own_goal_position(ai,&gx,&gy);
 if (get_heading(ai,&hx,&hy))
 {
  rx=ai->st.self->cx-hx*80.0;
  ry=ai->st.self->cy-hy*80.0;
  if (rx>FIELD_MARGIN&&rx<FIELD_W-FIELD_MARGIN&&ry>FIELD_MARGIN&&ry<FIELD_H-FIELD_MARGIN&&fabs(rx-gx)>GOAL_AREA)
  {
   move(ai,-REVERSE_POWER);
   return;
  }
 }
 stop(ai);
}

// 1 if the ball is right at our tongs
static int ball_in_tongs(struct RoboAI *ai)
{
 double ang;

 if (ai->st.self==NULL||ai->st.ball==NULL) return 0;
 if (dist(ai->st.self->cx,ai->st.self->cy,ai->st.ball->cx,ai->st.ball->cy)>TONGS_DIST) return 0;
 if (!angle_to(ai,ai->st.ball->cx,ai->st.ball->cy,&ang)) return 0;
 return fabs(ang)<TONGS_ANGLE;
}

// ball close enough to the goal to just shoot
static int near_goal(struct RoboAI *ai)
{
 double gx,gy;

 goal_position(ai,&gx,&gy);
 return dist(ai->st.ball->cx,ai->st.ball->cy,gx,gy)<SHOOT_DIST;
}

// how far we're turned away from the shot line (radians). returns 0 if we can't tell
static int shot_error(struct RoboAI *ai, double *err)
{
 double hx,hy,lx,ly;

 if (!shot_dir(ai,&lx,&ly)||!get_heading(ai,&hx,&hy)) return 0;
 *err=signed_angle(hx,hy,lx,ly);
 return 1;
}

/*
 Carry the ball towards the goal. Returns 1 when it's time to shoot,
 -1 if we should line up properly instead (dribbled too long without lining up).
*/
static int dribble(struct RoboAI *ai, int frames)
{
 double err;

 if (!shot_error(ai,&err))
 {
  stop(ai);
  return 0;
 }
 if (fabs(err)<KICK_ANGLE_TOL*DEG)
 {
  if (near_goal(ai)||frames>=DRIBBLE_MAX) return 1;	// close enough or carried long enough
 }
 else if (frames>=DRIBBLE_MAX) return -1;

 drive_steer(DRIBBLE_POWER,err);	// turn so the ball heads along the shot line
 return 0;
}

static double sign_of(double v)
{
 return v<0?-1.0:1.0;
}

/*
 SOCCER (states 1-99)
   1  : initial state, decide what to do
   2  : defense (get between the ball and our goal, then creep up)
   50 : score attempt (go get the ball)
   51 : score edge   (ball near a wall, aim at the near side of the goal)
   52 : score center (aim at the middle of the goal)
   53 : score cross  (aim at the side of the goal away from the opponent)
   61-64 : shooting, same as penalty/chase (behind ball, aim, creep, kick)
   70 : dribble (ball in our tongs, carry it towards the goal then kick)
*/
void update_state_soccer(struct RoboAI *ai)
{
 static int possession_b=0;	// keep last known possession
 static int dribble_frames=0;	// how long we've been carrying the ball
 static int gave_up=0;		// 1 after a dribble that didn't work out, until the ball leaves our tongs
 int r;
 double err;
 int x,loops;
 int in_prekick_position_b,is_ball_near_edge_b,opponent_position_b,ball_position_b,in_defense_position_b;
 double gx,gy;

 x=check_possession(ai);
 if (x!=-1) possession_b=x;

 // finish a kick no matter what
 if (ai->st.state==64)
 {
  if (approach_and_kick(ai,60)) ai->st.state=1;	// score -> initial state
  return;
 }

 // can't see the ball or ourselves: stop and start over when we can
 if (ai->st.self==NULL||ai->st.ball==NULL)
 {
  stop(ai);
  ai->st.state=1;
  return;
 }

 // don't run into the opponent
 if (opp_blocking(ai))
 {
  if (ai->st.state==70)
  {
   ai->st.state=64;		// we have the ball and they're right in front: shoot now
   fprintf(stderr,"soccer: opponent in front while dribbling, shooting\n");
   return;
  }
  back_off(ai);
  fprintf(stderr,"soccer: opponent in the way, backing off\n");
  ai->st.state=1;
  return;
 }

 in_prekick_position_b=in_prekick_position(ai);
 is_ball_near_edge_b=is_ball_near_edge(ai);
 opponent_position_b=opponent_position(ai);
 ball_position_b=ball_position(ai);
 in_defense_position_b=in_defense_position(ai);

 fprintf(stderr,"soccer: state=%d possession=%d edge=%d opp_pos=%d ball_pos=%d defending=%d\n",ai->st.state,possession_b,is_ball_near_edge_b,opponent_position_b,ball_position_b,in_defense_position_b);

 loops=0;
 reevaluate:
 if (++loops>8)	// shouldn't happen, but never loop forever inside one frame
 {
  stop(ai);
  return;
 }

 switch (ai->st.state)
 {
  case 1: // initial state
   if (possession_b==2) ai->st.state=2;	// initial state -> defense
   else ai->st.state=50;			// initial state -> score attempt
   goto reevaluate;

  case 2: // defense
   own_goal_position(ai,&gx,&gy);
   if (possession_b==2&&dist(gx,gy,ai->st.ball->cx,ai->st.ball->cy)>DEFENSE_DIST)
   {
    if (in_defense_position_b==1) soccer_defend(ai,1);	// creep closer to opponent
    else soccer_defend(ai,0);			// move to defense position
   }
   else
   {
    ai->st.state=50;	// defense -> score attempt (also clears the ball if it's right by our goal)
    goto reevaluate;
   }
   break;

  case 50: // score attempt
   aim_offset_y=0;
   if (possession_b==2)
   {
    ai->st.state=2;	// score attempt -> defense
    goto reevaluate;
   }
   if (possession_b==1||in_prekick_position_b)	// we have it (or we're lined up behind it)
   {
    if (is_ball_near_edge_b) ai->st.state=51;			// score attempt -> score edge
    else if (opponent_position_b==ball_position_b) ai->st.state=53;	// score attempt -> score cross
    else if (opponent_position_b==0) ai->st.state=53;		// score attempt -> score cross
    else ai->st.state=52;					// score attempt -> score center
    goto reevaluate;
   }
   soccer_get_ball(ai);	// get possession
   break;

  case 51: // score edge: aim at the side of the goal the ball is on
   aim_offset_y=sign_of(ai->st.ball->cy-FIELD_H/2.0)*GOAL_AIM_OFFSET;
   ai->st.state=61;
   goto reevaluate;

  case 52: // score center
   aim_offset_y=0;
   ai->st.state=61;
   goto reevaluate;

  case 53: // score cross: aim away from the opponent
   if (opponent_position_b==2) aim_offset_y=GOAL_AIM_OFFSET;		// opponent at the top, aim low
   else if (opponent_position_b==1) aim_offset_y=-GOAL_AIM_OFFSET;	// opponent at the bottom, aim high
   else aim_offset_y=-sign_of(ai->st.ball->cy-FIELD_H/2.0)*GOAL_AIM_OFFSET;	// opponent central, shoot across
   ai->st.state=61;
   goto reevaluate;

  case 61: case 62: case 63: // shooting
   if (possession_b==2)
   {
    ai->st.state=2;	// opponent took it -> defense
    goto reevaluate;
   }
   // ball at our tongs, facing the goal side and still far from the goal: carry it there
   if (!ball_in_tongs(ai)) gave_up=0;
   else if (!gave_up&&!near_goal(ai)&&shot_error(ai,&err)&&fabs(err)<DRIBBLE_START_ANGLE)
   {
    dribble_frames=0;
    ai->st.state=70;	// shooting -> dribble
    goto reevaluate;
   }
   if (approach_and_kick(ai,60)) ai->st.state=1;
   break;

  case 70: // dribble
   if (possession_b==2)
   {
    ai->st.state=2;	// opponent took it -> defense
    goto reevaluate;
   }
   if (!ball_in_tongs(ai))
   {
    ai->st.state=50;	// lost the ball -> score attempt
    goto reevaluate;
   }
   dribble_frames++;
   r=dribble(ai,dribble_frames);
   if (r==1) ai->st.state=64;		// dribble -> kick
   else if (r==-1)
   {
    gave_up=1;
    ai->st.state=61;	// couldn't line up while carrying -> go behind the ball
   }
   break;

  default:
   ai->st.state=1;	// return to initial state
   goto reevaluate;
 }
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

void update_state(struct RoboAI *ai)
{
 ai->DPhead=clearDP(ai->DPhead);

 if (ai->st.state<100) update_state_soccer(ai);
 else if (ai->st.state<200) update_state_penalty(ai);
 else if (ai->st.state<300) chase_test(ai);
}
