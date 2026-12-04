function out = simulate_binary(proxy, modelName, opts)
% Change only RPC serialization; retain all model and solver options.
opts.OutputFormat = 'MatFile';
encoded = proxy.plecs.simulate(modelName, opts);
assert(ischar(encoded) || isstring(encoded), 'Expected base64 MAT-file response');
bytes = matlab.net.base64decode(encoded);
clear encoded;
folder = fullfile(fileparts(mfilename('fullpath')), 'transfer_cache');
if ~isfolder(folder), mkdir(folder); end
file = fullfile(folder,'last_rpc_transfer.mat');
fid = fopen(file,'wb');
assert(fid >= 0, 'Cannot save binary RPC transfer');
fwrite(fid,bytes,'uint8');
fclose(fid);
fprintf('BINARY_RPC_TRANSFER bytes=%d\n',numel(bytes));
clear bytes;
out = load(file);
assert(isfield(out,'Time') && isfield(out,'Values'), 'MAT-file has unexpected output fields');
end
