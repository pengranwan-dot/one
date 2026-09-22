rm -rf python_lib
mkdir python_lib
python -m grpc_tools.protoc -I . --python_betterproto_out=python_lib *.proto