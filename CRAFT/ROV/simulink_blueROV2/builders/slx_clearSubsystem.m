function slx_clearSubsystem(subPath)
% slx_clearSubsystem  Remove all existing blocks and lines inside a Subsystem.

lines = find_system(subPath, 'FindAll', 'on', 'SearchDepth', 1, 'Type', 'line');
for k = 1:numel(lines)
    delete_line(lines(k));
end
blocks = find_system(subPath, 'SearchDepth', 1, 'Type', 'Block');
for k = 1:numel(blocks)
    if ~strcmp(blocks{k}, subPath)
        delete_block(blocks{k});
    end
end
end
