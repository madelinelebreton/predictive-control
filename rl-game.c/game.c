// "Who says 20 first" game played against RL computer  
// Madeline LeBreton for 4AX4
// user function by Martin v. M. 
// using value iteration, because the game model is well known

// build: gcc -O2 -o game_rl game.c -lm
// run: ./game_rl

#include <stdio.h>
#include <stdlib.h>
#include <time.h>
#include <math.h>
#include <string.h>

int  score;   /* Globals */
char in[20];
// V[s] is the value of score s for the current player
int V[20]; // +1 if they can force a win, -1 if they will lose to smart opponent


// written by MVM
int user(void)
{
 int i=0;
 while(i!=1 && i!=2){
    printf("We are at %-2d, add 1 or 2 ? ",score);
    fgets(in,10,stdin);
    i=atoi(in);
  };
 return(i);
}

// implement the value iteration function
int computer(void)
{
  int V[22], i, a, b; // i is move to pick, a is result of picking 1, b picking 2
  V[20]=V[21] = -1; // lost because someone aleady said 20

  // value iteration: "learn" the model (value V[s] for each state)
  for (int s = 19; s >=0; s--) { // value iteration, working backward
    a = -V[s+1]; // value of choosing 1, negative because it'll be opponent's turn
    b = -V[s+2]; // value of choosing 2

    V[s] = (a > b) ? a:b; // take the best of the 2 values
  }

  // pick the move for the real score
  a = -V[score+1];
  b = -V[score+2];
  if (a>b) i=1; // 1 is higher value move, pick 1
  else if (a<b) i=2; // 2 is higher value
  else i = rand() %2 + 1;

  printf("We are at %2d Computer adds %d \n", score, i);
  return i;
}

// MVM function: hard code the "land on 2,5,8,11,14,17 strategy"
int computer2(void)
{
 if (score% 3==1) return(1);
 if (score %3==0)return(2);
 else return(rand() %2+1);
}



int main(void)
{
  srand(time(NULL)); 
  int i;
  printf(" Who says first 20 \n \n");
  score=0;
  i=0;
  while(i!=1 && i!=2){
    printf("Who goes first: you=1 computer=2 ? "); // if the computer goes first, player always loses.
    fgets(in,10,stdin);
    i=atoi(in);
  };
  if(i==2)score=computer();
  while(score <=20){
    score=score+user();
    if(score>=20) {printf(" YOU WIN !!\n ");break;};
    score=score+computer();
    if(score>=20) {printf(" I WIN !! \n ");break;};
 };
return(0);
};

// strategy to beat computer: choose to play first, then aim to land on 2, 5, 8, 11, 14, 17