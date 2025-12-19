from app import app

if __name__ == "__main__":
    print("🚀 Server started on http://localhost:5000")
    app.run(port=5000, debug=True, use_reloader=False)
