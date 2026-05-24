import asyncio
import websockets
import json

# WebSocket server handler
async def handle_client(websocket, path):
    print(f"New connection from {websocket.remote_address}")
    
    try:
        async for message in websocket:
            print(f"Message received: {message}")
            
            # Parse the received JSON data
            try:
                data = json.loads(message)
                rows = data.get("rows", "N/A")
                cols = data.get("cols", "N/A")
                seed = data.get("seed", "N/A")
                percentage = data.get("percentage", "N/A")
                
                print(f"Grid parameters received - Rows: {rows}, Cols: {cols}, Seed: {seed}, Wall Percentage: {percentage}")
                
                # Sending a response back to the client (optional)
                response = {
                    "status": "success",
                    "message": "Data received successfully!"
                }
                await websocket.send(json.dumps(response))

            except json.JSONDecodeError as e:
                print("Failed to decode JSON:", e)

    except websockets.ConnectionClosed as e:
        print(f"Connection closed: {e.reason}")

# Start the WebSocket server
async def main():
    host = '172.16.12.81'  # Specific host IP address
    port = 3000             # WebSocket server port
    server = await websockets.serve(handle_client, host, port)
    print(f"Server started at ws://{host}:{port}")
    await server.wait_closed()

# Run the WebSocket server
asyncio.run(main())
