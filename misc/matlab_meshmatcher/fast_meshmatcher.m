
x2 = var1(:,1);
y2 = var1(:,2);
x1 = var2(:,1);
y1 = var2(:,2);

options2 = optimoptions('particleswarm', ...
    'MaxIterations', 20, ...        % Limit max iterations
    'MaxStallIterations', 20, ...    % Stop if no improvement for 50 iterations
    'FunctionTolerance', 1e-6, ...   % Stop if function improvement is below 1e-6
    'SwarmSize', 40)    ;        % Number of particles in the swarm
                  % Show progress 50,40 // 10,30,0.133 //30,10,0.11 (worse)
                  % //20,20 (verygood/not solid) 0.11 //0.2 (very good
                  % /solid) consider increase the swarn size to be
                  % consistent
tic

x0 = [0, 0, 0];
lb = [-0.5, -0.5, -0.5];  % Lower bounds
ub = [0.5, 0.5, 0.5];     % Upper bounds
grid_size = 10;

objective = @(obj) meshmatch(x1,y1,x2,y2,obj,grid_size);
x_opt = particleswarm(objective, 3, lb, ub,options2);

[x2,y2] = transformation(x_opt,x2,y2);
lb = [-0.4, -0.4, -0.4];  % Lower bounds
ub = [0.4, 0.4, 0.4];     % Upper bounds
grid_size = 50;

objective = @(obj) meshmatch(x1,y1,x2,y2,obj,grid_size);
x_opt = particleswarm(objective, 3, lb, ub,options2);

[x2,y2] = transformation(x_opt,x2,y2);
lb = [-0.3, -0.3, -0.3];  % Lower bounds
ub = [0.3, 0.3, 0.3];     % Upper bounds
grid_size = 100;

objective = @(obj) meshmatch(x1,y1,x2,y2,obj,grid_size);
x_opt = particleswarm(objective, 3, lb, ub,options2);


toc

meshmatchfig(x1,y1,x2,y2,x_opt,grid_size)

%% FUNCTIONS
function out = meshmatch(x1,y1,x2,y2,obj,grid_size)
    theta_rad = obj(1); % Rotation angle
    dx = obj(2); % Translation in x
    dy = obj(3); % Translation in y

    T = [cos(theta_rad), -sin(theta_rad); 
     sin(theta_rad),  cos(theta_rad)];


    P = [x2 y2];
    P_transformed = T * P';
    x2 = P_transformed(1, :)';
    y2 = P_transformed(2, :)';
    
    maxx = max([x1;x2]);
    minx = min([x1;x2]);
    maxy = max([y1;y2]);
    miny = min([y1;y2]);

    dx = round(dx / (maxx - minx) * (grid_size - 1) + 1);
    dy = round(dy / (maxy - miny) * (grid_size - 1) + 1);
    


    oc1 = createmesh11(x1,y1,dx,dy,minx,miny,maxx,maxy,grid_size);
    oc2 = createmesh22(x2,y2,dx,dy,minx,miny,maxx,maxy,grid_size);
    out = sum(sum(abs(oc1-oc2)));
end

function [x2,y2] = transformation(obj,x2,y2)
    theta_rad = obj(1); % Rotation angle
    dx = obj(2); % Translation in x
    dy = obj(3); % Translation in y

    T = [cos(theta_rad), -sin(theta_rad); 
     sin(theta_rad),  cos(theta_rad)];

    P = [x2 y2];
    P_transformed = T * P';
    x2 = P_transformed(1, :)'+ones(size(P_transformed(1, :)'))*dx;
    y2 = P_transformed(2, :)'+ones(size(P_transformed(2, :)'))*dy;

end

function out = meshmatchfig(x1,y1,x2,y2,obj,grid_size)

    theta_rad = obj(1); % Rotation angle
    dx = obj(2); % Translation in x
    dy = obj(3); % Translation in y

    T = [cos(theta_rad), -sin(theta_rad); 
     sin(theta_rad),  cos(theta_rad)];

    P = [x2 y2];
    P_transformed = T * P';
    x2 = P_transformed(1, :)';
    y2 = P_transformed(2, :)';
    
    maxx = max([x1;x2]);
    minx = min([x1;x2]);
    maxy = max([y1;y2]);
    miny = min([y1;y2]);

    dx = round(dx / (maxx - minx) * (grid_size - 1) + 1);
    dy = round(dy / (maxy - miny) * (grid_size - 1) + 1);
    


    disp("starting createmesh1")
    oc1 = createmesh11(x1,y1,dx,dy,minx,miny,maxx,maxy,grid_size);
    oc2 = createmesh22(x2,y2,dx,dy,minx,miny,maxx,maxy,grid_size);
    out = sum(sum(abs(oc1-oc2)));
    
    figure;
    imagesc(oc1);
    colormap(gray);
    colorbar;
    title('LiDAR-Based Occupancy Grid with Uniform Scaling');
    xlabel('X');
    ylabel('Y');

    figure;
    imagesc(oc2);
    colormap(gray);
    colorbar;
    title('LiDAR-Based Occupancy Grid with Uniform Scaling');
    xlabel('X');
    ylabel('Y');

        figure;
    imagesc(oc1*1.5-oc2);
    colormap(gray);
    colorbar;
    title('LiDAR-Based Occupancy Grid with Uniform Scaling');
    xlabel('X');
    ylabel('Y');
end


function [x_scaled,y_scaled] = rescaler(valx,valy,minx,miny,maxx,maxy,grid_size)
    x_scaled = round((valx - minx) / (maxx - minx) * (grid_size - 1) + 1);
    y_scaled = round((valy - miny) / ((maxy) - miny) * (grid_size - 1) + 1);
end


function occupancy_grid1 = createmesh11(x1,y1,dx,dy,minx,miny,maxx,maxy,grid_size)
    occupancy_grid1 = zeros(grid_size + abs(dx), grid_size + abs(dy));  % Initialize grid with zeros
        
    % Convert to Cartesian coordinates
    [x11,y11] = rescaler(x1,y1,minx,miny,maxx,maxy,grid_size);

    
    if dx < 0
    x11 = x11 + abs(dx);
    end

    if dy < 0
    y11 = y11 + abs(dy);
    end
    
    x1 =x11;
    y1 =y11;

    % Loop through all LiDAR points
    for i = 1:length(x1)
        occupancy_grid1(x1(i), y1(i)) = 50;
    end

end


function occupancy_grid2 = createmesh22(x1,y1,dx,dy,minx,miny,maxx,maxy,grid_size)

    occupancy_grid2 = zeros(grid_size + abs(dx), grid_size + abs(dy));  % Initialize grid with zeros
        
    % Convert to Cartesian coordinates
    [x11,y11] = rescaler(x1,y1,minx,miny,maxx,maxy,grid_size);


    if dx > 0
    x11 = x11 + dx;
    end

    if dy > 0
    y11 = y11 + dy;
    end
        
    x1 =x11;
    y1 =y11;
    % Generate a meshgrid for illing
    
    % Loop through all LiDAR points
    for i = 1:length(x1)
           
        % Mark the actual obstacle as 1
        occupancy_grid2(x1(i), y1(i)) = 50;
    
    end

end


