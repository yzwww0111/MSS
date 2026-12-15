function slx_tag(blkPath, cnLabel)
% slx_tag  Attach a clean Chinese functional label to any Simulink block
% (shown directly below the block icon via AttributesFormatString) while
% keeping the block's ASCII Name safe for programmatic add_line wiring.

set_param(blkPath, ...
    'Description', cnLabel, ...
    'AttributesFormatString', '%<Description>');
end
