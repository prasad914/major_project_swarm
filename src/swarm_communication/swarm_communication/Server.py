import asyncio
import websockets
import json
import uuid

clients = {}  # To store connected clients

def generate_uuid():
    return str(uuid.uuid4())

async def handle_client(websocket, path):
    client_id = generate_uuid()

    try:
        async for message in websocket:
            message = json.loads(message)

            # Check if it's the first connection message from the client
            if message.get('isf') == "t":  
                # Client is connecting, handle initial connection
                await websocket.send(json.dumps({
                    'c': 't',  # Acknowledge connection
                    'message': 'Connected'
                }))
                print(f"Client {client_id} connected")

            # Handle receiving the four parameters
            elif message.get('isf') == "f":
                rows = message.get('rows')
                cols = message.get('cols')
                seed = message.get('seed')
                percentage = message.get('percentage')

                # Log the received values
                print(f"Received parameters from client {client_id}:")
                print(f"  Rows: {rows}")
                print(f"  Columns: {cols}")
                print(f"  Seed: {seed}")
                print(f"  Wall percentage: {percentage}")

                # Respond back with acknowledgment
                await websocket.send(json.dumps({
                    'c': 'received',
                    'message': 'Parameters received',
                    'rows': rows,
                    'cols': cols,
                    'seed': seed,
                    'percentage': percentage
                }))
                

    except websockets.ConnectionClosed:
        print(f"Client {client_id} disconnected")
    
    except Exception as e:
        print(f"Error with client {client_id}: {e}")

async def main():
    server = await websockets.serve(handle_client, "192.168.165.156", 3000)
    print("Server is hosted on ws://192.168.165.156:3000")
    await server.wait_closed()

# Start the WebSocket server
asyncio.run(main())
