import asyncio
import websockets
import cv2
import base64
import logging

# Set up logging for status updates
logging.basicConfig(level=logging.INFO)

async def video_stream(websocket, path):
    logging.info(f"Client connected: {websocket.remote_address}")
    
    # Open the video stream
    video_capture = cv2.VideoCapture(0)

    if not video_capture.isOpened():
        logging.error("Error: Unable to open video stream.")
        return

    try:
        logging.info("Video streaming started...")
        
        while video_capture.isOpened():
            ret, frame = video_capture.read()

            if ret:
                # Reduce the resolution of the frame
                desired_width = 320
                desired_height = 240
                resized_frame = cv2.resize(frame, (desired_width, desired_height))

                # Encode the frame as JPEG with 50% quality to reduce size
                encode_param = [int(cv2.IMWRITE_JPEG_QUALITY), 50]
                _, buffer = cv2.imencode('.jpg', resized_frame, encode_param)

                # Convert the frame to base64
                encoded_frame = base64.b64encode(buffer).decode('utf-8')

                # Send the frame over WebSocket
                await websocket.send(encoded_frame)

            # Control frame rate (approximately 15 fps)
            await asyncio.sleep(0.066)

    except websockets.exceptions.ConnectionClosed as e:
        logging.warning(f"Client disconnected: {websocket.remote_address}, Reason: {e}")
    finally:
        video_capture.release()
        logging.info("Video streaming stopped.")

# Start the WebSocket server and log its status
async def start_server():
    server = await websockets.serve(video_stream, '192.168.164.76', 8765)
    logging.info(f"WebSocket server started on ws://192.168.164.76:8765")
    await server.wait_closed()

# Run the server
asyncio.get_event_loop().run_until_complete(start_server())
asyncio.get_event_loop().run_forever()
