for pairing new controller
1 step. dereference // BP32.forgetBluetoothKeys();  
2 step. flash the code to esp32
3 step. pair the new controller with the esp32
4 step. reference BP32.forgetBluetoothKeys();  to avoid pairing by other controller

when esp32 paired with the controller, it will generate own bluetooth key.Thus using BP32.forgetBluetoothKeys() function to delete the key and build connection with new controller
