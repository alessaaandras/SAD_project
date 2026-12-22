function x=rv_rows(log)
x=squeeze(log.Data);
if ~log.IsTimeFirst, x=x'; end
assert(size(x,1)==numel(log.Time));
end
