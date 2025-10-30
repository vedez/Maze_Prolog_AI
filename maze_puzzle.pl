%% Maze Design

% create a dynamic grid (defining maze size)
:- dynamic maze_size/2.

set_grid(X,Y) :-
    retractall(maze_size(_,_)),
    assertz(maze_size(X,Y)).

% create walls
:- dynamic wall/2.

% example - add_walls([wall(1,1), wall(2,2), wall(3,3)]).
add_walls(List) :-
    retractall(wall(_, _)),
    maplist(assertz, List).

% create start and goal
:- dynamic start/1.
:- dynamic goal/1.

set_start(X,Y) :-
    retractall(start(_)),
    assertz(start((X,Y))).

set_goal(X,Y) :-
    retractall(goal(_)),
    assertz(goal((X,Y))).

% create terrain
:- dynamic terrain/3.

add_terrain(List) :-
    retractall(terrain(_,_,_)),
    maplist(assertz,List).  % terrain(X,Y,Cost) where cost = energy


% Legal Move Checker
% moves (L,R,U,D)
move((X,Y),(X1,Y)) :- X1 is X-1, valid_cell(X1, Y). % Left
move((X,Y),(X1,Y)) :- X1 is X+1, valid_cell(X1, Y). % Right
move((X,Y),(X,Y1)) :- Y1 is Y-1, valid_cell(X, Y1). % Up
move((X,Y),(X,Y1)) :- Y1 is Y+1, valid_cell(X, Y1). % Down

% validaty checker
valid_cell(X,Y) :-
    maze_size(MaxX, MaxY),
    X > 0, X =< MaxX,
    Y > 0, Y=< MaxY,
    \+ wall(X,Y). % False = Wall, True = No Wall

%% BFS Algorithm

% Building paths
% extend(Path, NewPaths) and findall/3
extend([Current|Rest], NewPaths) :-
    findall(
        [Next,Current|Rest],
        (
            move(Current, Next),
            \+ member(Next, [Current|Rest]) % prevents loop, no return
        ),
        NewPaths
    ).

% breadthfirst/3 implementation
% Once goal is found, do not find other solutions. Okay to assume as BFS will always return the shortest path first.
breadthfirst([[Goal|Rest] | _], Goal, [Goal | Rest]) :- !. % if queue starts with the goal, it is done

breadthfirst([CurrentPath | OtherPaths], Goal, Solution) :-
    extend(CurrentPath, NewPaths),  % new paths from the current
    append(OtherPaths, NewPaths, UpdatedQueue),  % add to the end of queue
    breadthfirst(UpdatedQueue, Goal, Solution).  % continue BFS

% breadthfirst() application on maze
bfs(Path) :-
    start(Start),
    goal(Goal),
    breadthfirst([[Start]], Goal, RevPath),
    reverse(RevPath, Path). % reverse back due to backward built

%% IDS Algorithm
% depth_limited(+Path, +Current, +Goal, +MaxDepth)
% recursive DFS with a depth limit
depth_limited(Path, Node, Goal, _, [Goal | Path]) :-
    Node = Goal. % current node = goal, completed

% New Path: [Node | Path], New Node: Next, New depth: D1
% from (Path, Node, Goal, Depth, Sol) <- ([Node | Path], Next, Goal, D1, Sol)
depth_limited(Path, Node, Goal, Depth, Sol) :-
    Depth > 0,
    move(Node, Next),
    \+ member(Next, Path),  % avoid loops
    D1 is Depth - 1, % depth counter
    depth_limited([Node | Path], Next, Goal, D1, Sol).

% runs one iteration of depth-limited() with specific depth limit
% return the path from Start to Goal if found within this depth
id_search(Depth, Start, Goal, Path) :-
    depth_limited([], Start, Goal, Depth, Path).

% ids() application on maze
ids(Path) :-
    start(Start),
    goal(Goal),
    between(0, inf, Depth), % increase depth (0)
    id_search(Depth, Start, Goal, RevPath),
    reverse(RevPath, Path), !. % once goal found, finished

%% A* Algorithm

% f(n) = g(n) + h(n) (path cost + estimated distance to goal)
% finds path with the lowest f(n) to expand first

% estimate distance to goal
% Using Manhattan Distance: H = |X1 - X| + |Y1 - Y |
% Heuristic - h(n)
heuristic((X,Y), H) :-
    goal((X1, Y1)),
    DX is abs(X1 - X),
    DY is abs(Y1 - Y),
    H is DX + DY.

% Actual Cost - g(n)
% assumption that normal cell = 1
%(important when terrains are introduced later)
cost((X, Y), Cost) :-
    terrain(X, Y, C), !, % if terrain exists, use this cost
    Cost = C.
cost(_, 1). % else, normal cell = 1

% moving to new square > update path > keeps track g & h
move_astar([Node|Path]/G/_, [Next,Node|Path]/NewG/H) :-
    move(Node, Next),
    \+ member(Next, [Node|Path]), % avoid revisiting
    cost(Next, StepCost), % get move cost
    NewG is G + StepCost, % update g(n) (add cost of new cell to total)
    heuristic(Next, H). % get h(n)

% generate all valid next paths
expand_astar(Path/G/H, ExpandedPaths) :-
    findall(NewPath, move_astar(Path/G/H, NewPath), ExpandedPaths).

% first, second, the rest - find best path
get_best([P1/G1/H1], P1/G1/H1) :- !.
get_best([P1/G1/H1, P2/G2/H2 | Rest], Best) :-
    F1 is G1 + H1,
    F2 is G2 + H2,
    ( F1 =< F2 ->
        get_best([P1/G1/H1 | Rest], Best)
    ;   get_best([P2/G2/H2 | Rest], Best)
    ).

% run A* on all porevious paths and newly generated paths
% if the best path leads to the goal, we’re done
astar(Paths, Path/G/H) :-
    get_best(Paths, Path/G/H),
    Path = [Current | _],
    goal(Current), !. % best path found - stop

% expand best path and keep searching
astar(Paths, Solution) :-
    get_best(Paths, BestPath), % lowest f(n) (best path)
    select(BestPath, Paths, OtherPaths), % note: remove element from list - > returns rest of list
    expand_astar(BestPath, NewPaths), % extend
    append(OtherPaths, NewPaths, UpdatedPaths), % combine
    astar(UpdatedPaths, Solution).

% A* - astar_path() application on maze
astar_path(Path, Cost) :-
    start(Start),
    heuristic(Start, H), % calculate h(n) for the start
    astar([[Start]/0/H], RevPath/Cost/_),
    reverse(RevPath, Path).

%% Standard Maze
standard_maze :-
    set_grid(10, 10),
    set_start(3, 7),
    set_goal(9, 2),
    add_walls([
        wall(1,1), wall(2,1), wall(3,1), wall(4,1),
        wall(4,2), wall(6,2), wall(8,2),
        wall(2,3), wall(6,3), wall(8,3), wall(9,3),
        wall(2,4), wall(3,4), wall(4,4), wall(5,4), wall(6,4),
        wall(5,5), wall(8,5), wall(10,5),
        wall(2,6), wall(3,6), wall(5,6), wall(7,6),
        wall(2,7), wall(5,7), wall(7,7),
        wall(9,8),
        wall(3,9), wall(4,9), wall(6,9), wall(8,9), wall(9,9),
        wall(1,10), wall(6,10)
    ]). % by row

%% Terrain Maze
terrain_maze :-
    set_grid(10, 10),
    set_start(2, 2),
    set_goal(10, 10),
    add_walls([
        wall(5,1), wall(6,1), wall(10,1),
        wall(3,2), wall(5,2), wall(6,2), wall(8,2), wall(10,2),
        wall(2,3), wall(3,3), wall(8,3),
        wall(5,4), wall(7,4), wall(8,4), wall(9,4),
        wall(1,5), wall(2,5), wall(3,5), wall(5,5), wall(7,5), wall(8,5), wall(9,5),
        wall(1,6), wall(9,6),
        wall(3,7), wall(5,7), wall(6,7), wall(7,7),
        wall(2,8), wall(3,8), wall(6,8), wall(9,8),
        wall(2,9), wall(3,9), wall(4,9), wall(6,9), wall(8,9), wall(9,9)
    ]),
    add_terrain([ % Cost = 5
        terrain(1,10,5),
        terrain(4,4,5),
        terrain(8,6,5)
    ]).
