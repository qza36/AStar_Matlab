function path = A_star_search(map,MAX_X,MAX_Y)
    %pre-process the grid map, add offset
    size_map = size(map,1);
    Y_offset = 0;
    X_offset = 0;
    
    %Define the 2D grid map array.
    %Obstacle=-1, Target = 0, Start=1
    MAP=2*(ones(MAX_X,MAX_Y));
    
    %Initialize MAP with location of the target
    xval=floor(map(size_map, 1)) + X_offset;
    yval=floor(map(size_map, 2)) + Y_offset;
    xTarget=xval;
    yTarget=yval;
    MAP(xval,yval)=0;
    
    %Initialize MAP with location of the obstacle
    for i = 2: size_map-1
        xval=floor(map(i, 1)) + X_offset;
        yval=floor(map(i, 2)) + Y_offset;
        MAP(xval,yval)=-1;
    end 
    
    %Initialize MAP with location of the start point
    xval=floor(map(1, 1)) + X_offset;
    yval=floor(map(1, 2)) + Y_offset;
    xStart=xval;
    yStart=yval;
    MAP(xval,yval)=1;

    %%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
    %LISTS USED FOR ALGORITHM
    %%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
    %OPEN LIST STRUCTURE
    %--------------------------------------------------------------------------
    %IS ON LIST 1/0 |X val |Y val |Parent X val |Parent Y val |h(n) |g(n)|f(n)|
    %--------------------------------------------------------------------------
    OPEN=[];
    %CLOSED LIST STRUCTURE
    %--------------
    %X val | Y val |
    %--------------
    % CLOSED=zeros(MAX_VAL,2);
    CLOSED=[];

    %Put all obstacles on the Closed list
    k=1;%Dummy counter
    for i=1:MAX_X
        for j=1:MAX_Y
            if(MAP(i,j) == -1)
                CLOSED(k,1)=i;
                CLOSED(k,2)=j;
                k=k+1;
            end
        end
    end
    CLOSED_COUNT=size(CLOSED,1);
    %set the starting node as the first node
    xNode=xval;
    yNode=yval;
    OPEN_COUNT=1;
    goal_distance=distance(xNode,yNode,xTarget,yTarget);
    path_cost=0;
    OPEN(OPEN_COUNT,:)=insert_open(xNode,yNode,xNode,yNode,goal_distance,path_cost,goal_distance);
    %OPEN(OPEN_COUNT,1)=0;
    CLOSED_COUNT=CLOSED_COUNT+1;
    CLOSED(CLOSED_COUNT,1)=xNode;
    CLOSED(CLOSED_COUNT,2)=yNode;
    NoPath=1;
    while(1)  
        i_min  = min_fn(OPEN,OPEN_COUNT,xTarget,yTarget); % 返回Openlist中最小代价最小的节点的索引，矩阵的行

        % 检查路径
        if i_min == -1
            NoPath = 1;
            break;
        end

        xNode=OPEN(i_min,2); %X 坐标
        yNode=OPEN(i_min,3); %Y 坐标
        path_cost=OPEN(i_min,7);    %gn

        if xNode == xTarget && yNode == yTarget %是否找到路径
            NoPath=0; 
            break;
        end

        %被弹出的加入 CLOSED
        OPEN(i_min, 1) = 0;  % 标记为已关闭
        CLOSED_COUNT=CLOSED_COUNT+1;
        CLOSED(CLOSED_COUNT,1)=xNode;
        CLOSED(CLOSED_COUNT,2)=yNode;

        exp_node_arr = expand_array(xNode,yNode,path_cost,xTarget,yTarget,CLOSED,MAX_X,MAX_Y); % 拓展当前节点邻居

        exp_node_count = size(exp_node_arr,1);


        for exp_i=1:exp_node_count%插入节点
            x_exp=exp_node_arr(exp_i,1);
            y_exp=exp_node_arr(exp_i,2);
            exp_node_hn=exp_node_arr(exp_i,3);
            exp_node_gn=exp_node_arr(exp_i,4);
            exp_node_fn=exp_node_arr(exp_i,5);

            node_idx = node_index(OPEN,x_exp,y_exp); %检查节点是否在 OPENLIST 中

            if node_idx == -1 %不在 OPNELIST 中
                OPEN_COUNT = OPEN_COUNT+1;
                OPEN(OPEN_COUNT,:)=insert_open(x_exp,y_exp,xNode,yNode,exp_node_hn,exp_node_gn,exp_node_fn);
            else
                if exp_node_gn < OPEN(node_idx,7) % 更新路径
                    OPEN(node_idx,:)=insert_open(x_exp,y_exp,xNode,yNode,exp_node_hn,exp_node_gn,exp_node_fn);
                end
            end
        end
    end 
   path = []; %路径生成
   if NoPath ==0 
       path_x = xTarget;
       path_y = yTarget;
       path_count = 1;
       path(path_count,:)= [path_x,path_y];

       target_idx = node_index(OPEN,xTarget,yTarget);
       parent_x = OPEN(target_idx,4);
       parent_y = OPEN(target_idx,5);
       while ~(parent_x == xval && parent_y == yval)
           path_count=path_count+1;
           path(path_count,:) = [parent_x,parent_y];

           parent_idx = node_index(OPEN,parent_x,parent_y);

           temp_x = OPEN(parent_idx,4);
           temp_y = OPEN(parent_idx,5);
           parent_x = temp_x;
           parent_y = temp_y;
       end

       path_count = path_count+1;
       path(path_count,:)=[xval,yval];

       path=flip(path);
   end
end
