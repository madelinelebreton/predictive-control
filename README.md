RL game: uses value iteration to compute value of actions in each state, stored in V[s]
Iteratively calculates the best moves, starting from the end (V[19]), only requires 1 pass because it never uses estimated values.

if the computer goes first, it always wins
<img width="261" height="213" alt="image" src="https://github.com/user-attachments/assets/b45c96fb-83ce-4372-a479-2f2e55f7733b" />          
<img width="260" height="210" alt="image" src="https://github.com/user-attachments/assets/2ba1fa55-8a63-44cb-b6a5-6cc9926d3f0c" />

Strategy to win: choose to go first, and aim to land on 2, 5, 8, 11, 14, 17 by adapting to whatever the computer picks
  
<img width="263" height="215" alt="image" src="https://github.com/user-attachments/assets/4ad7cb3b-4b8b-49e6-b1cb-982ebc512298" />
