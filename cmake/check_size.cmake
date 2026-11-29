# cmake -DFILE=<file> -DMAX_SIZE=<bytes> -P check_size.cmake: fail if FILE is larger than
# MAX_SIZE bytes (0: no limit).
file(SIZE "${FILE}" _size)
if(MAX_SIZE GREATER 0 AND _size GREATER MAX_SIZE)
    message(FATAL_ERROR "${FILE} is ${_size} bytes, more than ${MAX_SIZE}")
endif()
