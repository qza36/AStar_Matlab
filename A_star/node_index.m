function n_index = node_index(OPEN, xval, yval)
    %This function returns the index of the location of a node in the list OPEN
    %Returns -1 if the node is not found    
    open_size = size(OPEN, 1);  % 获取 OPEN 列表的行数
    
    % 边界检查：如果 OPEN 为空
    if open_size == 0
        n_index = -1;
        return;
    end
    
    i = 1;
    while i <= open_size && (OPEN(i, 2) ~= xval || OPEN(i, 3) ~= yval)
        i = i + 1;
    end
    
    % 检查是否找到
    if i > open_size
        n_index = -1;  % 未找到
    else
        n_index = i;   % 找到，返回索引
    end
end